/*
 * QNX AEB-Guard: Deterministic Safety Kernel & Resource Manager (/dev/aeb_guard)
 *
 * Architecture:
 *  - Thread 1 (SCHED_FIFO prio 40, isolated channel): 100 Hz (10 ms) timer pulse loop
 *    running closed-form delay-aware 1D CBF + 3-state Synergistic Simplex FSM + ClockCycles() jitter
 *  - Thread 2 (Main dispatch loop): QNX Resource Manager (/dev/aeb_guard & /dev/aeb_guard_ismr)
 *    + synchronous QNX MsgSend/MsgReceive IPC handlers (AI report, Sim state, Supervisor)
 *  - Thread 3 (Low-priority TCP telemetry server on io-sock :9000): 20 Hz JSON stream to host HUD
 *  - Thread 4 (Low-priority TCP control server on io-sock :9001): live fault-injection & scenario cmds
 */

#include <arpa/inet.h>
#include <errno.h>
#include <math.h>
#include <netinet/in.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <sys/iofunc.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/resmgr.h>
#include <sys/slog2.h>
#include <sys/syspage.h>

#include "aeb_proto.h"

#define LOOP_PERIOD_NS          10000000L /* 10 ms = 100 Hz */
#define LOOP_PERIOD_US          10000.0
#define GRAVITY_MPS2            9.80665f
#define D_MIN_SAFE_M            2.5f
#define H_WARN_M                6.0f
#define H_CRIT_M                0.0f
#define H_REENTER_M             (H_WARN_M + 2.0f) /* Hysteresis band */
#define CBF_GAMMA               1.2f
#define ACTUATOR_DELAY_S        0.030f
#define RECOVERY_DEADLINE_TICKS 3u   /* 30 ms bounded recovery transient (Shojaei 2026) */
#define REENTER_HEALTHY_TICKS   20u  /* 200 ms healthy streak before reverse switch */
#define BLEND_RAMP_TICKS        5u   /* 50 ms smooth reverse-switch ramp */
#define OOD_Z_THRESH            3.5f
#define ISMR_RING_CAP           128u
#define JITTER_HIST_CAP         2048u
#define RT_PULSE_CODE           (_PULSE_CODE_MINAVAIL + 1)

typedef struct {
    uint64_t tick;
    uint64_t cyc;
    aeb_fsm_state_t   prev_state;
    aeb_fsm_state_t   new_state;
    aeb_reason_code_t reason;
    float   d_m;
    float   v_mps;
    float   h_cbf;
    float   aoi_ms;
    float   jitter_us;
    int32_t ai_pid;
} ismr_event_t;

typedef struct {
    pthread_mutex_t lock;
    uint64_t cps;

    /* Operational mode: false = Synergistic Reverse-Switching, true = Classical Latching Simplex */
    bool latching_mode;

    /* Vehicle & environment state */
    uint32_t scenario_id;
    uint32_t requested_scenario;
    uint32_t scenario_seq;
    bool     awaiting_sim_reset;
    uint64_t prev_sim_tick;
    float    prev_sim_v_lead;
    float    a_lead_est;
    uint32_t collision_count;
    float    d_m;
    float    v_ego;
    float    v_lead;
    float    mu_road;
    float    eta_pad;
    float    mass_ratio;
    float    override_mu;
    float    override_eta;

    /* Latest AI report */
    bool     ai_seen;
    int32_t  ai_pid;
    uint64_t ai_seq;
    uint64_t ai_rx_cyc;
    float    ai_risk;
    float    ai_accel;
    float    ai_ood;
    bool     ai_crc_bad;
    uint32_t ai_restarts;
    float    last_recovery_ms;
    uint32_t active_fault;

    /* Safety & FSM outputs */
    aeb_fsm_state_t   fsm_state;
    aeb_reason_code_t last_reason;
    float    a_max_eff;
    float    h_cbf;
    float    min_h_cbf;
    float    a_safe;
    float    a_applied;
    float    prev_a_applied;
    float    max_jerk_mps3;
    float    blend_alpha;
    float    aoi_ms;
    float    aoi_budget_ms;
    uint32_t transient_ticks;
    uint32_t healthy_streak;
    uint32_t ramp_ticks;

    /* Real-time & RTAEval telemetry */
    uint64_t tick_count;
    uint64_t ai_nominal_ticks;
    uint64_t blend_ticks;
    uint64_t failsafe_ticks;
    uint64_t last_tick_cyc;
    double   last_jitter_us;
    double   max_jitter_us;
    double   jitter_ring[JITTER_HIST_CAP];
    uint32_t jitter_ring_idx;
    uint32_t jitter_ring_len;

    double   last_ipc_us;
    double   max_ipc_us;

    /* ISMR black-box ring buffer */
    ismr_event_t events[ISMR_RING_CAP];
    uint32_t event_head;
    uint32_t event_count;

    slog2_buffer_t slog_buf;
} guard_ctx_t;

static guard_ctx_t g_ctx;
static volatile sig_atomic_t g_running = 1;
static iofunc_attr_t g_attr_status;
static iofunc_attr_t g_attr_ismr;

static float clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/* Guarantee RFC 8259 compliant JSON even when BITFLIP injects NaN/Inf into AI fields */
static float safe_json_f(float x, float fallback) {
    return isfinite(x) ? x : fallback;
}

static const char *fsm_name(aeb_fsm_state_t s) {
    switch (s) {
        case FSM_AI_NOMINAL:        return "AI_NOMINAL";
        case FSM_GUARDED_BLEND:     return "GUARDED_BLEND";
        case FSM_FAILSAFE_OVERRIDE: return "FAILSAFE_OVERRIDE";
        default:                    return "UNKNOWN";
    }
}

static const char *reason_name(aeb_reason_code_t r) {
    switch (r) {
        case REASON_NONE:              return "NONE";
        case REASON_CBF_WARN:          return "CBF_WARN";
        case REASON_CBF_CRITICAL:      return "CBF_CRITICAL";
        case REASON_AOI_BREACH:        return "AOI_BREACH";
        case REASON_BITFLIP_NUMERIC:   return "BITFLIP_NUMERIC";
        case REASON_HALLUCINATION:     return "HALLUCINATION";
        case REASON_OOD_HIGH:          return "OOD_HIGH";
        case REASON_AI_DEAD:           return "AI_DEAD";
        case REASON_RECOVERY_COMPLETE: return "RECOVERY_COMPLETE";
        case REASON_CRC_ERROR:         return "CRC_ERROR";
        default:                       return "UNKNOWN";
    }
}

static const char *fault_name(uint32_t f) {
    switch (f) {
        case FAULT_CLEAR:                 return "NONE";
        case FAULT_CPU_STRESS:            return "CPU_STRESS";
        case FAULT_SLOW_PERCEPTION:       return "SLOW_PERCEPTION";
        case FAULT_BITFLIP_HALLUCINATION: return "BITFLIP_HALLUCINATION";
        case FAULT_SIGKILL_AI:            return "SIGKILL_AI";
        default:                          return "UNKNOWN";
    }
}

static void record_ismr_event(guard_ctx_t *c, aeb_fsm_state_t prev, aeb_fsm_state_t next, aeb_reason_code_t reason) {
    ismr_event_t *ev = &c->events[c->event_head];
    ev->tick = c->tick_count;
    ev->cyc = ClockCycles();
    ev->prev_state = prev;
    ev->new_state = next;
    ev->reason = reason;
    ev->d_m = c->d_m;
    ev->v_mps = c->v_ego;
    ev->h_cbf = c->h_cbf;
    ev->aoi_ms = c->aoi_ms;
    ev->jitter_us = (float)c->last_jitter_us;
    ev->ai_pid = c->ai_pid;

    c->event_head = (c->event_head + 1u) % ISMR_RING_CAP;
    if (c->event_count < ISMR_RING_CAP) c->event_count++;

    if (c->slog_buf != NULL) {
        slog2f(c->slog_buf, 100, SLOG2_NOTICE,
               "ISMR tick=%llu %s->%s reason=%s d=%.2f v=%.2f h=%.2f aoi=%.1fms jitter=%.1fus pid=%d",
               (unsigned long long)ev->tick, fsm_name(prev), fsm_name(next),
               reason_name(reason), ev->d_m, ev->v_mps, ev->h_cbf,
               ev->aoi_ms, ev->jitter_us, ev->ai_pid);
    }
}

static void reset_metrics_locked(guard_ctx_t *c) {
    c->ai_nominal_ticks = 0;
    c->blend_ticks = 0;
    c->failsafe_ticks = 0;
    c->min_h_cbf = 999.0f;
    c->max_jerk_mps3 = 0.0f;
    c->prev_a_applied = 0.0f;
    c->collision_count = 0;
    c->transient_ticks = 0;
    c->healthy_streak = 0;
    c->ramp_ticks = 0;
    c->fsm_state = FSM_AI_NOMINAL;
    c->last_reason = REASON_NONE;
}

/* Closed-form 1D delay-aware CBF + Synergistic Simplex FSM step (O(1), <2 us) */
static void safety_step_locked(guard_ctx_t *c, uint64_t now_cyc) {
    c->tick_count++;

    /* 1. Measure real ClockCycles() 100 Hz loop jitter */
    if (c->last_tick_cyc != 0) {
        double dt_us = ((double)(now_cyc - c->last_tick_cyc) * 1e6) / (double)c->cps;
        double jitter = fabs(dt_us - LOOP_PERIOD_US);
        c->last_jitter_us = jitter;
        if (jitter > c->max_jitter_us) c->max_jitter_us = jitter;
        c->jitter_ring[c->jitter_ring_idx] = jitter;
        c->jitter_ring_idx = (c->jitter_ring_idx + 1u) % JITTER_HIST_CAP;
        if (c->jitter_ring_len < JITTER_HIST_CAP) c->jitter_ring_len++;
    }
    c->last_tick_cyc = now_cyc;

    /* 2. Dynamic road adhesion & brake-pad wear effective max deceleration */
    float mu = (c->override_mu > 0.0f) ? c->override_mu : c->mu_road;
    float eta = (c->override_eta > 0.0f) ? c->override_eta : c->eta_pad;
    float a_max = clampf(mu * eta * c->mass_ratio * GRAVITY_MPS2, 1.5f, 9.8f);
    c->a_max_eff = a_max;

    /* 3. Velocity-adaptive Age-of-Information (AoI) budget (Xu et al. 2025) */
    float v_eff = (c->v_ego > 1.0f) ? c->v_ego : 1.0f;
    float aoi_budget = clampf((0.60f / v_eff) * 1000.0f, 15.0f, 60.0f);
    c->aoi_budget_ms = aoi_budget;

    if (c->ai_seen && now_cyc >= c->ai_rx_cyc) {
        c->aoi_ms = (float)(((double)(now_cyc - c->ai_rx_cyc) * 1e3) / (double)c->cps);
    } else {
        c->aoi_ms = 999.0f;
    }

    /* 4. Closed-form Asymmetric Delay-Aware 1D Control Barrier Function (RSS + Molnar et al. 2022)
     * Ego is physically bounded by degraded road adhesion & brake-pad wear (a_max = mu * eta * g),
     * whereas a healthy lead vehicle on the same road can decelerate up to a_lead_max (~1.15 * mu * g).
     */
    float a_lead_max = clampf(mu * 1.15f * GRAVITY_MPS2, a_max, 9.8f);
    float tau_eff = ACTUATOR_DELAY_S + clampf(c->aoi_ms * 1e-3f, 0.0f, 0.25f);
    float d_ego_stop = (c->v_ego * tau_eff) + ((c->v_ego * c->v_ego) / (2.0f * a_max));
    float d_lead_stop = (c->v_lead * c->v_lead) / (2.0f * a_lead_max);
    float d_stop = d_ego_stop - d_lead_stop;
    if (d_stop < 0.0f) d_stop = 0.0f;
    float h = c->d_m - D_MIN_SAFE_M - d_stop;
    c->h_cbf = h;
    if (!c->awaiting_sim_reset && h < c->min_h_cbf) c->min_h_cbf = h;

    float a_safe = 0.0f;
    if (h <= H_CRIT_M) {
        a_safe = -a_max;
    } else if (h < H_WARN_M) {
        /* Exact CBF-QP constraint: dh/dt + gamma*h >= 0, accounting for lead braking */
        float lead_term = (a_lead_max > 0.1f) ? ((c->v_lead / a_lead_max) * c->a_lead_est) : 0.0f;
        float num = (c->v_lead - c->v_ego) + lead_term + CBF_GAMMA * h;
        float denom = tau_eff + (c->v_ego / a_max);
        if (denom < 0.15f) denom = 0.15f;
        float req = num / denom;
        a_safe = clampf(req, -a_max, 0.0f);
    }
    c->a_safe = a_safe;

    /* 5. Physics-consistency, bit-flip, CRC & OOD verification in TCB */
    bool numeric_bad = (!isfinite(c->ai_accel)) || (!isfinite(c->ai_risk)) ||
                       (!isfinite(c->ai_ood)) || (c->ai_accel < -10.5f) ||
                       (c->ai_accel > 4.5f) || (c->ai_risk < 0.0f) || (c->ai_risk > 1.0f);

    float v_rel = c->v_ego - c->v_lead;
    float ttc_kin = (v_rel > 0.2f) ? (c->d_m / v_rel) : 99.0f;
    bool hallucination = c->ai_seen && (
        (h < H_WARN_M && c->ai_risk < 0.20f && c->ai_accel > -0.5f) ||
        (ttc_kin < 2.5f && c->ai_risk < 0.20f && c->ai_accel > -1.0f)
    );
    bool aoi_breach = (!c->ai_seen) || (c->aoi_ms > aoi_budget);
    bool ood_high = c->ai_seen && (c->ai_ood > OOD_Z_THRESH);

    /* 6. 3-State Synergistic Simplex FSM (or Classical Latching Simplex when latching_mode=true) */
    aeb_fsm_state_t prev = c->fsm_state;
    aeb_fsm_state_t next = prev;
    aeb_reason_code_t reason = REASON_NONE;

    if (c->ai_crc_bad) {
        next = FSM_FAILSAFE_OVERRIDE;
        reason = REASON_CRC_ERROR;
        c->healthy_streak = 0;
    } else if (numeric_bad) {
        next = FSM_FAILSAFE_OVERRIDE;
        reason = REASON_BITFLIP_NUMERIC;
        c->healthy_streak = 0;
    } else if (hallucination) {
        next = FSM_FAILSAFE_OVERRIDE;
        reason = REASON_HALLUCINATION;
        c->healthy_streak = 0;
    } else if (h <= H_CRIT_M) {
        next = FSM_FAILSAFE_OVERRIDE;
        reason = REASON_CBF_CRITICAL;
        c->healthy_streak = 0;
    } else if (aoi_breach || ood_high) {
        c->healthy_streak = 0;
        c->transient_ticks++;
        if (c->latching_mode || prev == FSM_FAILSAFE_OVERRIDE || c->transient_ticks > RECOVERY_DEADLINE_TICKS) {
            next = FSM_FAILSAFE_OVERRIDE;
            reason = aoi_breach ? REASON_AOI_BREACH : REASON_OOD_HIGH;
        } else {
            next = FSM_GUARDED_BLEND;
            reason = aoi_breach ? REASON_AOI_BREACH : REASON_OOD_HIGH;
        }
    } else {
        c->transient_ticks = 0;
        c->healthy_streak++;

        if (prev == FSM_FAILSAFE_OVERRIDE) {
            if (!c->latching_mode && h > H_REENTER_M && c->healthy_streak >= REENTER_HEALTHY_TICKS) {
                next = FSM_GUARDED_BLEND;
                c->ramp_ticks = 1;
                reason = REASON_RECOVERY_COMPLETE;
            }
        } else if (prev == FSM_GUARDED_BLEND) {
            if (h <= H_WARN_M) {
                next = FSM_GUARDED_BLEND;
                c->ramp_ticks = 0;
                reason = REASON_CBF_WARN;
            } else if (!c->latching_mode && h > H_REENTER_M && c->healthy_streak >= REENTER_HEALTHY_TICKS) {
                c->ramp_ticks++;
                if (c->ramp_ticks >= BLEND_RAMP_TICKS) {
                    next = FSM_AI_NOMINAL;
                    reason = REASON_RECOVERY_COMPLETE;
                }
            }
        } else {
            if (h <= H_WARN_M) {
                next = c->latching_mode ? FSM_FAILSAFE_OVERRIDE : FSM_GUARDED_BLEND;
                reason = REASON_CBF_WARN;
            }
        }
    }

    c->fsm_state = next;
    if (next != prev) {
        c->last_reason = reason;
        record_ismr_event(c, prev, next, reason);
    }

    /* 7. Applied longitudinal acceleration & jerk tracking */
    float applied;
    if (next == FSM_AI_NOMINAL) {
        c->blend_alpha = 1.0f;
        applied = clampf(c->ai_accel, -a_max, 2.0f);
        c->ai_nominal_ticks++;
    } else if (next == FSM_GUARDED_BLEND) {
        float alpha_h = clampf((h - H_CRIT_M) / (H_WARN_M - H_CRIT_M), 0.0f, 1.0f);
        float alpha_r = (c->ramp_ticks > 0) ? clampf((float)c->ramp_ticks / (float)BLEND_RAMP_TICKS, 0.0f, 1.0f) : alpha_h;
        float alpha = (alpha_h < alpha_r) ? alpha_h : alpha_r;
        if (aoi_breach || ood_high) alpha *= 0.25f;
        c->blend_alpha = alpha;
        applied = alpha * clampf(c->ai_accel, -a_max, 2.0f) + (1.0f - alpha) * a_safe;
        c->blend_ticks++;
    } else {
        c->blend_alpha = 0.0f;
        applied = a_safe;
        c->failsafe_ticks++;
    }

    float jerk = fabsf(applied - c->prev_a_applied) / 0.010f;
    if (c->tick_count > 5 && jerk > c->max_jerk_mps3) c->max_jerk_mps3 = jerk;
    c->prev_a_applied = applied;
    c->a_applied = applied;
}

/* Dedicated isolated real-time 100 Hz thread (SCHED_FIFO prio 40) */
static void *rt_control_thread(void *arg) {
    (void)arg;
    int chid = ChannelCreate(_NTO_CHF_PRIVATE);
    if (chid == -1) {
        perror("rt ChannelCreate");
        return NULL;
    }
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    if (coid == -1) {
        perror("rt ConnectAttach");
        ChannelDestroy(chid);
        return NULL;
    }

    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, coid, 40, RT_PULSE_CODE, 0);
    timer_t tid;
    if (timer_create(CLOCK_MONOTONIC, &ev, &tid) == -1) {
        perror("rt timer_create");
        return NULL;
    }

    struct itimerspec its;
    its.it_value.tv_sec = 0;
    its.it_value.tv_nsec = LOOP_PERIOD_NS;
    its.it_interval.tv_sec = 0;
    its.it_interval.tv_nsec = LOOP_PERIOD_NS;
    timer_settime(tid, 0, &its, NULL);

    struct _pulse pulse;
    while (g_running) {
        int rcvid = MsgReceivePulse(chid, &pulse, sizeof(pulse), NULL);
        if (rcvid == 0 && pulse.code == RT_PULSE_CODE) {
            uint64_t now = ClockCycles();
            pthread_mutex_lock(&g_ctx.lock);
            safety_step_locked(&g_ctx, now);
            pthread_mutex_unlock(&g_ctx.lock);
        }
    }

    timer_delete(tid);
    ConnectDetach(coid);
    ChannelDestroy(chid);
    return NULL;
}

static int cmp_double(const void *a, const void *b) {
    double da = *(const double *)a;
    double db = *(const double *)b;
    return (da > db) - (da < db);
}

static void compute_jitter_percentiles(const guard_ctx_t *c, double *p50, double *p95, double *p99) {
    if (c->jitter_ring_len == 0) {
        *p50 = *p95 = *p99 = 0.0;
        return;
    }
    double tmp[JITTER_HIST_CAP];
    memcpy(tmp, c->jitter_ring, c->jitter_ring_len * sizeof(double));
    qsort(tmp, c->jitter_ring_len, sizeof(double), cmp_double);
    uint32_t n = c->jitter_ring_len;
    *p50 = tmp[(uint32_t)(0.50 * (n - 1))];
    *p95 = tmp[(uint32_t)(0.95 * (n - 1))];
    *p99 = tmp[(uint32_t)(0.99 * (n - 1))];
}

static int format_status_json(char *buf, size_t cap) {
    pthread_mutex_lock(&g_ctx.lock);
    double p50, p95, p99;
    compute_jitter_percentiles(&g_ctx, &p50, &p95, &p99);
    uint64_t denom = g_ctx.ai_nominal_ticks + g_ctx.blend_ticks + g_ctx.failsafe_ticks;
    double util = (denom > 0) ? (100.0 * (double)g_ctx.ai_nominal_ticks / (double)denom) : 0.0;
    float mu = (g_ctx.override_mu > 0.0f) ? g_ctx.override_mu : g_ctx.mu_road;
    float eta = (g_ctx.override_eta > 0.0f) ? g_ctx.override_eta : g_ctx.eta_pad;
    int len = snprintf(buf, cap,
        "{\"tick\":%llu,\"mode\":\"%s\",\"scenario\":%u,\"fsm\":\"%s\",\"reason\":\"%s\","
        "\"fault\":\"%s\",\"d_m\":%.2f,\"v_ego\":%.2f,\"v_lead\":%.2f,"
        "\"mu\":%.2f,\"eta_pad\":%.2f,\"a_max_eff\":%.2f,"
        "\"h_cbf\":%.2f,\"min_h_cbf\":%.2f,\"a_safe\":%.2f,\"a_applied\":%.2f,\"alpha\":%.2f,"
        "\"ai_pid\":%d,\"ai_risk\":%.3f,\"ai_accel\":%.2f,\"ai_ood\":%.2f,"
        "\"ai_restarts\":%u,\"last_recovery_ms\":%.1f,"
        "\"aoi_ms\":%.2f,\"aoi_budget_ms\":%.1f,\"ipc_us\":{\"last\":%.1f,\"max\":%.1f},"
        "\"jitter_us\":{\"last\":%.2f,\"p50\":%.2f,\"p95\":%.2f,\"p99\":%.2f,\"max\":%.2f},"
        "\"rtaeval\":{\"ac_utilization_pct\":%.1f,\"max_jerk_mps3\":%.1f,\"collisions\":%u},"
        "\"ismr_events\":%u}\n",
        (unsigned long long)g_ctx.tick_count,
        g_ctx.latching_mode ? "LATCHING" : "SYNERGISTIC",
        g_ctx.scenario_id,
        fsm_name(g_ctx.fsm_state), reason_name(g_ctx.last_reason),
        fault_name(g_ctx.active_fault),
        safe_json_f(g_ctx.d_m, 0.0f), safe_json_f(g_ctx.v_ego, 0.0f), safe_json_f(g_ctx.v_lead, 0.0f),
        safe_json_f(mu, 0.85f), safe_json_f(eta, 1.0f), safe_json_f(g_ctx.a_max_eff, 0.0f),
        safe_json_f(g_ctx.h_cbf, 0.0f), safe_json_f(g_ctx.min_h_cbf, 0.0f),
        safe_json_f(g_ctx.a_safe, 0.0f), safe_json_f(g_ctx.a_applied, 0.0f), safe_json_f(g_ctx.blend_alpha, 0.0f),
        g_ctx.ai_pid, safe_json_f(g_ctx.ai_risk, -1.0f), safe_json_f(g_ctx.ai_accel, -999.0f), safe_json_f(g_ctx.ai_ood, -1.0f),
        g_ctx.ai_restarts, safe_json_f(g_ctx.last_recovery_ms, 0.0f),
        safe_json_f(g_ctx.aoi_ms, 0.0f), safe_json_f(g_ctx.aoi_budget_ms, 0.0f),
        isfinite(g_ctx.last_ipc_us) ? g_ctx.last_ipc_us : 0.0,
        isfinite(g_ctx.max_ipc_us) ? g_ctx.max_ipc_us : 0.0,
        isfinite(g_ctx.last_jitter_us) ? g_ctx.last_jitter_us : 0.0,
        isfinite(p50) ? p50 : 0.0, isfinite(p95) ? p95 : 0.0, isfinite(p99) ? p99 : 0.0,
        isfinite(g_ctx.max_jitter_us) ? g_ctx.max_jitter_us : 0.0,
        isfinite(util) ? util : 0.0, safe_json_f(g_ctx.max_jerk_mps3, 0.0f), g_ctx.collision_count,
        g_ctx.event_count);
    pthread_mutex_unlock(&g_ctx.lock);
    return len;
}

static int format_ismr_jsonl(char *buf, size_t cap) {
    pthread_mutex_lock(&g_ctx.lock);
    int off = 0;
    uint32_t start = (g_ctx.event_count < ISMR_RING_CAP) ? 0u : g_ctx.event_head;
    for (uint32_t i = 0; i < g_ctx.event_count && off < (int)cap - 256; i++) {
        const ismr_event_t *ev = &g_ctx.events[(start + i) % ISMR_RING_CAP];
        int n = snprintf(buf + off, cap - (size_t)off,
            "{\"tick\":%llu,\"prev\":\"%s\",\"next\":\"%s\",\"reason\":\"%s\","
            "\"d_m\":%.2f,\"v_mps\":%.2f,\"h_cbf\":%.2f,\"aoi_ms\":%.2f,\"jitter_us\":%.2f,\"ai_pid\":%d}\n",
            (unsigned long long)ev->tick, fsm_name(ev->prev_state), fsm_name(ev->new_state),
            reason_name(ev->reason), safe_json_f(ev->d_m, 0.0f), safe_json_f(ev->v_mps, 0.0f),
            safe_json_f(ev->h_cbf, 0.0f), safe_json_f(ev->aoi_ms, 0.0f), safe_json_f(ev->jitter_us, 0.0f), ev->ai_pid);
        if (n > 0) off += n;
    }
    pthread_mutex_unlock(&g_ctx.lock);
    return off;
}

/* POSIX read() for /dev/aeb_guard and /dev/aeb_guard_ismr */
static int io_read_handler(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK) return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;

    char buf[16384];
    int len;
    if (ocb->attr == &g_attr_ismr) {
        len = format_ismr_jsonl(buf, sizeof(buf));
    } else {
        len = format_status_json(buf, sizeof(buf));
    }
    if (len < 0) return EIO;
    if (ocb->offset >= len) {
        _IO_SET_READ_NBYTES(ctp, 0);
        return _RESMGR_NPARTS(0);
    }
    int nleft = len - (int)ocb->offset;
    int nbytes = ((int)msg->i.nbytes < nleft) ? (int)msg->i.nbytes : nleft;
    MsgReply(ctp->rcvid, nbytes, buf + ocb->offset, (size_t)nbytes);
    ocb->offset += nbytes;
    return _RESMGR_NOREPLY;
}

/* Synchronous QNX MsgSend/MsgReceive IPC handler for AI, Sim, and Supervisor */
static int ipc_msg_handler(message_context_t *ctp, int code, unsigned flags, void *handle) {
    (void)code; (void)flags; (void)handle;
    uint16_t mtype = 0;
    memcpy(&mtype, ctp->msg, sizeof(mtype));
    uint64_t now = ClockCycles();

    if (mtype == AEB_MSG_AI_REPORT && ctp->info.msglen >= (int)sizeof(aeb_ai_report_msg_t)) {
        aeb_ai_report_msg_t m;
        memcpy(&m, ctp->msg, sizeof(m));
        if (m.magic != AEB_PROTO_MAGIC) {
            MsgError(ctp->rcvid, EINVAL);
            return 0;
        }
        uint32_t expected_crc = aeb_checksum32(&m, (uint32_t)offsetof(aeb_ai_report_msg_t, crc32));
        aeb_ai_reply_t rep;
        memset(&rep, 0, sizeof(rep));

        pthread_mutex_lock(&g_ctx.lock);
        g_ctx.ai_seen = true;
        g_ctx.ai_pid = m.ai_pid;
        g_ctx.ai_seq = m.seq;
        g_ctx.ai_rx_cyc = (m.timestamp_cyc > 0 && m.timestamp_cyc <= now) ? m.timestamp_cyc : now;
        g_ctx.ai_risk = m.risk_score;
        g_ctx.ai_accel = m.accel_cmd;
        g_ctx.ai_ood = m.ood_zscore;
        g_ctx.ai_crc_bad = (m.crc32 != expected_crc);

        if (m.timestamp_cyc > 0 && now >= m.timestamp_cyc) {
            double ipc_us = ((double)(now - m.timestamp_cyc) * 1e6) / (double)g_ctx.cps;
            g_ctx.last_ipc_us = ipc_us;
            if (ipc_us < 50000.0 && ipc_us > g_ctx.max_ipc_us) g_ctx.max_ipc_us = ipc_us;
        }

        rep.magic = AEB_PROTO_MAGIC;
        rep.fsm_state = (uint32_t)g_ctx.fsm_state;
        rep.active_fault = g_ctx.active_fault;
        rep.scenario_id = g_ctx.scenario_id;
        rep.distance_m = g_ctx.d_m;
        rep.ego_speed_mps = g_ctx.v_ego;
        rep.lead_speed_mps = g_ctx.v_lead;
        rep.mu_road = (g_ctx.override_mu > 0.0f) ? g_ctx.override_mu : g_ctx.mu_road;
        rep.eta_pad = (g_ctx.override_eta > 0.0f) ? g_ctx.override_eta : g_ctx.eta_pad;
        rep.h_cbf_m = g_ctx.h_cbf;
        rep.guard_tick = g_ctx.tick_count;
        pthread_mutex_unlock(&g_ctx.lock);

        MsgReply(ctp->rcvid, EOK, &rep, sizeof(rep));
        return 0;
    }

    if (mtype == AEB_MSG_SIM_STATE && ctp->info.msglen >= (int)sizeof(aeb_sim_state_msg_t)) {
        aeb_sim_state_msg_t m;
        memcpy(&m, ctp->msg, sizeof(m));
        if (m.magic != AEB_PROTO_MAGIC) {
            MsgError(ctp->rcvid, EINVAL);
            return 0;
        }
        aeb_sim_reply_t rep;
        memset(&rep, 0, sizeof(rep));

        pthread_mutex_lock(&g_ctx.lock);
        if (g_ctx.awaiting_sim_reset) {
            if (m.tick == 0 && m.scenario_id == g_ctx.requested_scenario) {
                g_ctx.awaiting_sim_reset = false;
                g_ctx.scenario_id = m.scenario_id;
                g_ctx.d_m = m.distance_m;
                g_ctx.v_ego = m.ego_speed_mps;
                g_ctx.v_lead = m.lead_speed_mps;
                g_ctx.mu_road = m.mu_road;
                g_ctx.eta_pad = m.eta_pad;
                g_ctx.mass_ratio = (m.mass_ratio > 0.5f) ? m.mass_ratio : 1.0f;
                g_ctx.prev_sim_tick = 0;
                g_ctx.prev_sim_v_lead = m.lead_speed_mps;
                g_ctx.a_lead_est = 0.0f;
                reset_metrics_locked(&g_ctx);
            }
            /* Else ignore stale tick from previous scenario until vehicle_sim acknowledges reset */
        } else {
            if (m.tick == 0 || m.tick < g_ctx.prev_sim_tick) {
                g_ctx.a_lead_est = 0.0f;
                g_ctx.prev_sim_v_lead = m.lead_speed_mps;
            } else if (m.tick > g_ctx.prev_sim_tick) {
                float dt_s = (float)(m.tick - g_ctx.prev_sim_tick) * 0.010f;
                float a_inst = (m.lead_speed_mps - g_ctx.prev_sim_v_lead) / dt_s;
                g_ctx.a_lead_est = clampf(a_inst, -9.8f, 0.0f);
                g_ctx.prev_sim_v_lead = m.lead_speed_mps;
            }
            g_ctx.prev_sim_tick = m.tick;
            g_ctx.scenario_id = m.scenario_id;
            g_ctx.d_m = m.distance_m;
            g_ctx.v_ego = m.ego_speed_mps;
            g_ctx.v_lead = m.lead_speed_mps;
            g_ctx.mu_road = m.mu_road;
            g_ctx.eta_pad = m.eta_pad;
            g_ctx.mass_ratio = (m.mass_ratio > 0.5f) ? m.mass_ratio : 1.0f;
            if (m.collision_flag) g_ctx.collision_count++;
        }

        rep.magic = AEB_PROTO_MAGIC;
        rep.fsm_state = (uint32_t)g_ctx.fsm_state;
        rep.reason_code = (uint32_t)g_ctx.last_reason;
        rep.requested_scenario = g_ctx.requested_scenario;
        rep.scenario_seq = g_ctx.scenario_seq;
        rep.applied_accel_mps2 = g_ctx.a_applied;
        rep.h_cbf_m = g_ctx.h_cbf;
        rep.blend_alpha = g_ctx.blend_alpha;
        rep.override_mu = g_ctx.override_mu;
        rep.override_eta = g_ctx.override_eta;
        rep.guard_tick = g_ctx.tick_count;
        pthread_mutex_unlock(&g_ctx.lock);

        MsgReply(ctp->rcvid, EOK, &rep, sizeof(rep));
        return 0;
    }

    if (mtype == AEB_MSG_SUPERVISOR && ctp->info.msglen >= (int)sizeof(aeb_supervisor_msg_t)) {
        aeb_supervisor_msg_t m;
        memcpy(&m, ctp->msg, sizeof(m));
        pthread_mutex_lock(&g_ctx.lock);
        g_ctx.ai_restarts = m.restart_count;
        g_ctx.last_recovery_ms = m.recovery_ms;
        g_ctx.ai_pid = m.new_pid;
        record_ismr_event(&g_ctx, g_ctx.fsm_state, g_ctx.fsm_state, REASON_AI_DEAD);
        pthread_mutex_unlock(&g_ctx.lock);
        MsgReply(ctp->rcvid, EOK, NULL, 0);
        return 0;
    }

    MsgError(ctp->rcvid, ENOSYS);
    return 0;
}

static bool send_all(int fd, const char *buf, size_t len) {
    size_t sent = 0;
    while (sent < len) {
        ssize_t wr = send(fd, buf + sent, len - sent, MSG_NOSIGNAL);
        if (wr <= 0) {
            if (wr < 0 && errno == EINTR) continue;
            return false;
        }
        sent += (size_t)wr;
    }
    return true;
}

static int create_listen_socket(int port) {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    int yes = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons((uint16_t)port);
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 || listen(fd, 4) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

/* Low-priority TCP telemetry stream (20 Hz JSONL on port 9000) */
static void *tcp_telem_thread(void *arg) {
    (void)arg;
    int srv = create_listen_socket(AEB_TELEM_TCP_PORT);
    if (srv < 0) return NULL;

    while (g_running) {
        int cli = accept(srv, NULL, NULL);
        if (cli < 0) {
            if (errno == EINTR) continue;
            usleep(100000);
            continue;
        }
        char buf[1536];
        while (g_running) {
            int len = format_status_json(buf, sizeof(buf));
            if (len > 0) {
                if (!send_all(cli, buf, (size_t)len)) break;
            }
            usleep(50000); /* 20 Hz HUD update */
        }
        close(cli);
    }
    close(srv);
    return NULL;
}

/* Low-priority TCP control/fault-injection server (port 9001) */
static void *tcp_ctrl_thread(void *arg) {
    (void)arg;
    int srv = create_listen_socket(AEB_CTRL_TCP_PORT);
    if (srv < 0) return NULL;

    while (g_running) {
        int cli = accept(srv, NULL, NULL);
        if (cli < 0) {
            if (errno == EINTR) continue;
            usleep(100000);
            continue;
        }
        char cmd[256];
        ssize_t n = recv(cli, cmd, sizeof(cmd) - 1, 0);
        if (n > 0) {
            cmd[n] = '\0';
            char resp[16384];
            int rlen = 0;
            if (strncmp(cmd, "FAULT CLEAR", 11) == 0) {
                pthread_mutex_lock(&g_ctx.lock);
                g_ctx.active_fault = FAULT_CLEAR;
                pthread_mutex_unlock(&g_ctx.lock);
                rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"fault\":\"NONE\"}\n");
            } else if (strncmp(cmd, "FAULT CPU_STRESS", 16) == 0) {
                pthread_mutex_lock(&g_ctx.lock);
                g_ctx.active_fault = FAULT_CPU_STRESS;
                pthread_mutex_unlock(&g_ctx.lock);
                rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"fault\":\"CPU_STRESS\"}\n");
            } else if (strncmp(cmd, "FAULT SLOW_PERCEPTION", 21) == 0) {
                pthread_mutex_lock(&g_ctx.lock);
                g_ctx.active_fault = FAULT_SLOW_PERCEPTION;
                pthread_mutex_unlock(&g_ctx.lock);
                rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"fault\":\"SLOW_PERCEPTION\"}\n");
            } else if (strncmp(cmd, "FAULT BITFLIP", 13) == 0) {
                pthread_mutex_lock(&g_ctx.lock);
                g_ctx.active_fault = FAULT_BITFLIP_HALLUCINATION;
                pthread_mutex_unlock(&g_ctx.lock);
                rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"fault\":\"BITFLIP_HALLUCINATION\"}\n");
            } else if (strncmp(cmd, "FAULT KILL_AI", 13) == 0) {
                int32_t target_pid = 0;
                pthread_mutex_lock(&g_ctx.lock);
                target_pid = g_ctx.ai_pid;
                g_ctx.active_fault = FAULT_CLEAR;
                g_ctx.ai_seen = false;
                pthread_mutex_unlock(&g_ctx.lock);
                if (target_pid > 1) kill(target_pid, SIGKILL);
                rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"killed_pid\":%d}\n", target_pid);
            } else if (strncmp(cmd, "SCENARIO ", 9) == 0) {
                uint32_t sc = (uint32_t)atoi(cmd + 9);
                if (sc < 1 || sc > 3) sc = 1;
                pthread_mutex_lock(&g_ctx.lock);
                g_ctx.requested_scenario = sc;
                g_ctx.scenario_seq++;
                g_ctx.awaiting_sim_reset = true;
                g_ctx.override_mu = 0.0f;
                g_ctx.override_eta = 0.0f;
                g_ctx.active_fault = FAULT_CLEAR;
                reset_metrics_locked(&g_ctx);
                pthread_mutex_unlock(&g_ctx.lock);
                rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"scenario\":%u}\n", sc);
            } else if (strncmp(cmd, "RESET_JITTER", 12) == 0) {
                pthread_mutex_lock(&g_ctx.lock);
                g_ctx.jitter_ring_idx = 0;
                g_ctx.jitter_ring_len = 0;
                g_ctx.max_jitter_us = 0.0;
                g_ctx.max_ipc_us = 0.0;
                pthread_mutex_unlock(&g_ctx.lock);
                rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"jitter_reset\":true}\n");
            } else if (strncmp(cmd, "ENV ", 4) == 0) {
                float mu = 0.0f, eta = 0.0f;
                if (sscanf(cmd + 4, "%f %f", &mu, &eta) == 2) {
                    pthread_mutex_lock(&g_ctx.lock);
                    g_ctx.override_mu = clampf(mu, 0.20f, 0.95f);
                    g_ctx.override_eta = clampf(eta, 0.40f, 1.00f);
                    pthread_mutex_unlock(&g_ctx.lock);
                    rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"mu\":%.2f,\"eta\":%.2f}\n", mu, eta);
                }
            } else if (strncmp(cmd, "MODE LATCHING", 13) == 0) {
                pthread_mutex_lock(&g_ctx.lock);
                g_ctx.latching_mode = true;
                reset_metrics_locked(&g_ctx);
                pthread_mutex_unlock(&g_ctx.lock);
                rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"mode\":\"LATCHING\"}\n");
            } else if (strncmp(cmd, "MODE SYNERGISTIC", 16) == 0) {
                pthread_mutex_lock(&g_ctx.lock);
                g_ctx.latching_mode = false;
                reset_metrics_locked(&g_ctx);
                pthread_mutex_unlock(&g_ctx.lock);
                rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"mode\":\"SYNERGISTIC\"}\n");
            } else if (strncmp(cmd, "ISMR", 4) == 0) {
                rlen = format_ismr_jsonl(resp, sizeof(resp));
            } else {
                rlen = format_status_json(resp, sizeof(resp));
            }
            if (rlen > 0) send_all(cli, resp, (size_t)rlen);
        }
        close(cli);
    }
    close(srv);
    return NULL;
}

static void handle_signal(int sig) {
    (void)sig;
    g_running = 0;
}

int main(int argc, char **argv) {
    signal(SIGINT, handle_signal);
    signal(SIGTERM, handle_signal);
    signal(SIGPIPE, SIG_IGN);

    memset(&g_ctx, 0, sizeof(g_ctx));
    pthread_mutex_init(&g_ctx.lock, NULL);
    g_ctx.cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
    g_ctx.scenario_id = SCENARIO_HIGHWAY_CUTIN;
    g_ctx.d_m = 65.0f;
    g_ctx.v_ego = 25.0f;
    g_ctx.v_lead = 25.0f;
    g_ctx.mu_road = 0.85f;
    g_ctx.eta_pad = 1.0f;
    g_ctx.mass_ratio = 1.0f;
    g_ctx.min_h_cbf = 999.0f;
    g_ctx.fsm_state = FSM_FAILSAFE_OVERRIDE;
    g_ctx.last_reason = REASON_AOI_BREACH;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--latching") == 0) g_ctx.latching_mode = true;
    }

    slog2_buffer_set_config_t scfg;
    memset(&scfg, 0, sizeof(scfg));
    scfg.num_buffers = 1;
    scfg.verbosity_level = SLOG2_INFO;
    scfg.buffer_set_name = "aeb_guard";
    scfg.buffer_config[0].buffer_name = "ismr";
    scfg.buffer_config[0].num_pages = 8;
    if (slog2_register(&scfg, &g_ctx.slog_buf, 0) != 0) g_ctx.slog_buf = NULL;

    /* Spawn isolated 100 Hz SCHED_FIFO prio 40 real-time thread */
    pthread_attr_t rt_attr;
    pthread_attr_init(&rt_attr);
    pthread_attr_setinheritsched(&rt_attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&rt_attr, SCHED_FIFO);
    struct sched_param rt_sp;
    memset(&rt_sp, 0, sizeof(rt_sp));
    rt_sp.sched_priority = 40;
    pthread_attr_setschedparam(&rt_attr, &rt_sp);
    pthread_t rt_tid;
    if (pthread_create(&rt_tid, &rt_attr, rt_control_thread, NULL) != 0) {
        perror("pthread_create rt_control_thread");
        return EXIT_FAILURE;
    }

    /* Spawn low-priority TCP telemetry & control threads on io-sock */
    pthread_t telem_tid, ctrl_tid;
    pthread_create(&telem_tid, NULL, tcp_telem_thread, NULL);
    pthread_create(&ctrl_tid, NULL, tcp_ctrl_thread, NULL);

    /* Main thread: QNX Resource Manager + MsgSend/MsgReceive IPC */
    dispatch_t *dpp = dispatch_create();
    if (!dpp) {
        perror("dispatch_create");
        return EXIT_FAILURE;
    }

    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof(rattr));
    rattr.nparts_max = 1;
    rattr.msg_max_size = 2048;

    resmgr_connect_funcs_t cfuncs;
    resmgr_io_funcs_t ifuncs;
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &cfuncs, _RESMGR_IO_NFUNCS, &ifuncs);
    ifuncs.read = io_read_handler;

    iofunc_attr_init(&g_attr_status, S_IFCHR | 0666, NULL, NULL);
    iofunc_attr_init(&g_attr_ismr, S_IFCHR | 0666, NULL, NULL);

    if (resmgr_attach(dpp, &rattr, AEB_GUARD_DEV_PATH, _FTYPE_ANY, 0, &cfuncs, &ifuncs, &g_attr_status) == -1) {
        perror("resmgr_attach /dev/aeb_guard");
        return EXIT_FAILURE;
    }
    if (resmgr_attach(dpp, &rattr, AEB_ISMR_DEV_PATH, _FTYPE_ANY, 0, &cfuncs, &ifuncs, &g_attr_ismr) == -1) {
        perror("resmgr_attach /dev/aeb_guard_ismr");
        return EXIT_FAILURE;
    }

    message_attr_t mattr;
    memset(&mattr, 0, sizeof(mattr));
    mattr.nparts_max = 1;
    mattr.msg_max_size = 2048;
    if (message_attach(dpp, &mattr, AEB_MSG_AI_REPORT, AEB_MSG_SUPERVISOR, ipc_msg_handler, NULL) == -1) {
        perror("message_attach");
        return EXIT_FAILURE;
    }

    printf("[aeb_guard] Active at %s & %s (RT prio 40 isolated, TCP :%d/:%d, mode=%s)\n",
           AEB_GUARD_DEV_PATH, AEB_ISMR_DEV_PATH, AEB_TELEM_TCP_PORT, AEB_CTRL_TCP_PORT,
           g_ctx.latching_mode ? "LATCHING" : "SYNERGISTIC");
    fflush(stdout);

    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    while (g_running) {
        if ((ctp = dispatch_block(ctp)) == NULL) {
            if (errno == EINTR) continue;
            break;
        }
        dispatch_handler(ctp);
    }

    printf("[aeb_guard] Shutdown after %llu ticks (max_jitter=%.2f us, events=%u).\n",
           (unsigned long long)g_ctx.tick_count, g_ctx.max_jitter_us, g_ctx.event_count);
    return EXIT_SUCCESS;
}
