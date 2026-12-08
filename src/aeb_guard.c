/*
 * QNX AEB-Guard: Deterministic Safety Resource Manager (/dev/aeb_guard)
 *
 * Implements:
 *  - QNX 8.0 Resource Manager exposing live JSON telemetry via /dev/aeb_guard
 *  - 100 Hz (10 ms) deterministic timer pulse loop (SCHED_FIFO priority 40)
 *  - ClockCycles() nanosecond-resolution loop jitter & latency instrumentation
 *  - Dynamic mu / brake-pad-wear delay-aware closed-form 1D Control Barrier Function
 *  - 3-state Synergistic Simplex FSM (AI_NOMINAL <-> GUARDED_BLEND <-> FAILSAFE_OVERRIDE)
 *    with Recovery-Deadline and hysteresis-guarded reverse switching
 *  - Velocity-adaptive Age-of-Information (AoI) freshness shield & physics-consistency check
 *  - slog2 + in-memory ISMR black-box event ring buffer
 */

#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <sys/iofunc.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/resmgr.h>
#include <sys/slog2.h>
#include <sys/syspage.h>

#include "aeb_proto.h"

#define LOOP_PERIOD_NS       10000000L /* 10 ms = 100 Hz */
#define LOOP_PERIOD_US       10000.0
#define GRAVITY_MPS2         9.80665f
#define D_MIN_SAFE_M         2.5f
#define H_WARN_M             6.0f
#define H_CRIT_M             0.0f
#define H_REENTER_M          (H_WARN_M + 2.0f) /* Hysteresis band */
#define CBF_GAMMA            1.2f
#define ACTUATOR_DELAY_S     0.030f
#define RECOVERY_DEADLINE_TICKS 3u   /* 30 ms bounded recovery transient */
#define REENTER_HEALTHY_TICKS   20u  /* 200 ms consecutive healthy AI frames */
#define BLEND_RAMP_TICKS        5u   /* 50 ms smooth reverse-switch ramp */
#define OOD_Z_THRESH            3.5f
#define ISMR_RING_CAP           64u
#define JITTER_HIST_CAP         2048u

typedef struct {
    uint64_t tick;
    uint64_t cyc;
    aeb_fsm_state_t prev_state;
    aeb_fsm_state_t new_state;
    aeb_reason_code_t reason;
    float d_m;
    float v_mps;
    float h_cbf;
    float aoi_ms;
    float jitter_us;
    int32_t ai_pid;
} ismr_event_t;

typedef struct {
    pthread_mutex_t lock;
    uint64_t cps; /* ClockCycles per second */

    /* Vehicle & environment state */
    float d_m;
    float v_ego;
    float v_lead;
    float mu_road;
    float eta_pad;
    float mass_ratio;
    bool  sim_attached;

    /* Latest AI report */
    bool     ai_seen;
    int32_t  ai_pid;
    uint64_t ai_seq;
    uint64_t ai_rx_cyc;
    float    ai_risk;
    float    ai_accel;
    float    ai_ood;

    /* Safety & FSM outputs */
    aeb_fsm_state_t   fsm_state;
    aeb_reason_code_t last_reason;
    float    a_max_eff;
    float    h_cbf;
    float    a_safe;
    float    a_applied;
    float    blend_alpha;
    float    aoi_ms;
    float    aoi_budget_ms;
    uint32_t transient_ticks;
    uint32_t healthy_streak;
    uint32_t ramp_ticks;

    /* RTAEval & real-time telemetry */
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

    /* ISMR black-box ring buffer */
    ismr_event_t events[ISMR_RING_CAP];
    uint32_t event_head;
    uint32_t event_count;

    slog2_buffer_t slog_buf;
} guard_ctx_t;

static guard_ctx_t g_ctx;
static volatile sig_atomic_t g_running = 1;

static float clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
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
        default:                       return "UNKNOWN";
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

/* Closed-form 1D delay-aware CBF + Synergistic Simplex FSM step (O(1), no QP) */
static void safety_step_locked(guard_ctx_t *c, uint64_t now_cyc) {
    c->tick_count++;

    /* 1. Measure real ClockCycles() loop jitter */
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
    float a_max = c->mu_road * c->eta_pad * c->mass_ratio * GRAVITY_MPS2;
    a_max = clampf(a_max, 1.5f, 9.8f);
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

    /* 4. Closed-form Delay-Aware 1D Control Barrier Function (Molnar et al. 2022) */
    float tau_eff = ACTUATOR_DELAY_S + clampf(c->aoi_ms * 1e-3f, 0.0f, 0.25f);
    float v_sq_diff = (c->v_ego * c->v_ego) - (c->v_lead * c->v_lead);
    if (v_sq_diff < 0.0f) v_sq_diff = 0.0f;
    float d_stop = (c->v_ego * tau_eff) + (v_sq_diff / (2.0f * a_max));
    float h = c->d_m - D_MIN_SAFE_M - d_stop;
    c->h_cbf = h;

    /* Analytic minimal safe deceleration satisfying dh/dt + gamma*h >= 0 */
    float a_safe = 0.0f;
    if (h <= H_CRIT_M) {
        a_safe = -a_max;
    } else if (h < H_WARN_M) {
        float denom = (c->v_ego > 0.5f) ? c->v_ego : 0.5f;
        float req = (a_max / denom) * ((c->v_lead - c->v_ego) + CBF_GAMMA * h);
        a_safe = clampf(req, -a_max, 0.0f);
    }
    c->a_safe = a_safe;

    /* 5. Physics-consistency, bit-flip & OOD verification in TCB */
    bool numeric_bad = (!isfinite(c->ai_accel)) || (!isfinite(c->ai_risk)) ||
                       (!isfinite(c->ai_ood)) || (c->ai_accel < -10.5f) ||
                       (c->ai_accel > 4.5f) || (c->ai_risk < 0.0f) || (c->ai_risk > 1.0f);

    float v_rel = c->v_ego - c->v_lead;
    float ttc_kin = (v_rel > 0.2f) ? (c->d_m / v_rel) : 99.0f;
    bool hallucination = (ttc_kin < 2.0f && h < H_WARN_M && c->ai_risk < 0.20f && c->ai_accel > -1.0f);
    bool aoi_breach = (!c->ai_seen) || (c->aoi_ms > aoi_budget);
    bool ood_high = (c->ai_ood > OOD_Z_THRESH);

    /* 6. 3-State Synergistic Simplex FSM with Recovery-Deadline & Reverse Switching */
    aeb_fsm_state_t prev = c->fsm_state;
    aeb_fsm_state_t next = prev;
    aeb_reason_code_t reason = REASON_NONE;

    if (numeric_bad) {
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
        if (prev == FSM_FAILSAFE_OVERRIDE || c->transient_ticks > RECOVERY_DEADLINE_TICKS) {
            next = FSM_FAILSAFE_OVERRIDE;
            reason = aoi_breach ? REASON_AOI_BREACH : REASON_OOD_HIGH;
        } else {
            next = FSM_GUARDED_BLEND;
            reason = aoi_breach ? REASON_AOI_BREACH : REASON_OOD_HIGH;
        }
    } else {
        /* AI frame is fresh, numerically valid, consistent, low-OOD, and h > H_CRIT */
        c->transient_ticks = 0;
        c->healthy_streak++;

        if (prev == FSM_FAILSAFE_OVERRIDE) {
            /* Hysteresis-guarded reverse switching (Phan 2019 / Nigam 2023) */
            if (h > H_REENTER_M && c->healthy_streak >= REENTER_HEALTHY_TICKS) {
                next = FSM_GUARDED_BLEND;
                c->ramp_ticks = 0;
                reason = REASON_RECOVERY_COMPLETE;
            }
        } else if (prev == FSM_GUARDED_BLEND) {
            if (h > H_REENTER_M && c->healthy_streak >= REENTER_HEALTHY_TICKS) {
                c->ramp_ticks++;
                if (c->ramp_ticks >= BLEND_RAMP_TICKS) {
                    next = FSM_AI_NOMINAL;
                    reason = REASON_RECOVERY_COMPLETE;
                }
            } else if (h <= H_WARN_M) {
                next = FSM_GUARDED_BLEND;
                reason = REASON_CBF_WARN;
            }
        } else {
            /* prev == FSM_AI_NOMINAL */
            if (h <= H_WARN_M) {
                next = FSM_GUARDED_BLEND;
                reason = REASON_CBF_WARN;
            }
        }
    }

    c->fsm_state = next;
    if (next != prev) {
        c->last_reason = reason;
        record_ismr_event(c, prev, next, reason);
    }

    /* 7. Compute applied acceleration & blend factor */
    if (next == FSM_AI_NOMINAL) {
        c->blend_alpha = 1.0f;
        c->a_applied = clampf(c->ai_accel, -a_max, 3.0f);
        c->ai_nominal_ticks++;
    } else if (next == FSM_GUARDED_BLEND) {
        float alpha_h = clampf((h - H_CRIT_M) / (H_WARN_M - H_CRIT_M), 0.0f, 1.0f);
        float alpha_r = (c->ramp_ticks > 0) ? clampf((float)c->ramp_ticks / (float)BLEND_RAMP_TICKS, 0.0f, 1.0f) : alpha_h;
        float alpha = (alpha_h < alpha_r) ? alpha_h : alpha_r;
        if (aoi_breach || ood_high) alpha *= 0.25f;
        c->blend_alpha = alpha;
        c->a_applied = alpha * clampf(c->ai_accel, -a_max, 3.0f) + (1.0f - alpha) * a_safe;
        c->blend_ticks++;
    } else {
        c->blend_alpha = 0.0f;
        c->a_applied = a_safe;
        c->failsafe_ticks++;
    }
}

static int timer_pulse_handler(message_context_t *ctp, int code, unsigned flags, void *handle) {
    (void)ctp; (void)code; (void)flags; (void)handle;
    uint64_t now = ClockCycles();
    pthread_mutex_lock(&g_ctx.lock);
    safety_step_locked(&g_ctx, now);
    pthread_mutex_unlock(&g_ctx.lock);
    return 0;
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

/* POSIX read() on /dev/aeb_guard returns live JSON status snapshot */
static int io_read_handler(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK) return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;

    char buf[1024];
    pthread_mutex_lock(&g_ctx.lock);
    double p50, p95, p99;
    compute_jitter_percentiles(&g_ctx, &p50, &p95, &p99);
    double util = (g_ctx.tick_count > 0)
        ? (100.0 * (double)g_ctx.ai_nominal_ticks / (double)g_ctx.tick_count)
        : 0.0;
    int len = snprintf(buf, sizeof(buf),
        "{\"tick\":%llu,\"fsm\":\"%s\",\"reason\":\"%s\","
        "\"d_m\":%.2f,\"v_ego\":%.2f,\"v_lead\":%.2f,"
        "\"mu\":%.2f,\"eta_pad\":%.2f,\"a_max_eff\":%.2f,"
        "\"h_cbf\":%.2f,\"a_safe\":%.2f,\"a_applied\":%.2f,\"alpha\":%.2f,"
        "\"ai_pid\":%d,\"ai_risk\":%.3f,\"ai_ood\":%.2f,"
        "\"aoi_ms\":%.2f,\"aoi_budget_ms\":%.1f,"
        "\"jitter_us\":{\"last\":%.2f,\"p50\":%.2f,\"p95\":%.2f,\"p99\":%.2f,\"max\":%.2f},"
        "\"ac_utilization_pct\":%.1f,\"ismr_events\":%u}\n",
        (unsigned long long)g_ctx.tick_count,
        fsm_name(g_ctx.fsm_state), reason_name(g_ctx.last_reason),
        g_ctx.d_m, g_ctx.v_ego, g_ctx.v_lead,
        g_ctx.mu_road, g_ctx.eta_pad, g_ctx.a_max_eff,
        g_ctx.h_cbf, g_ctx.a_safe, g_ctx.a_applied, g_ctx.blend_alpha,
        g_ctx.ai_pid, g_ctx.ai_risk, g_ctx.ai_ood,
        g_ctx.aoi_ms, g_ctx.aoi_budget_ms,
        g_ctx.last_jitter_us, p50, p95, p99, g_ctx.max_jitter_us,
        util, g_ctx.event_count);
    pthread_mutex_unlock(&g_ctx.lock);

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

static void handle_signal(int sig) {
    (void)sig;
    g_running = 0;
}

int main(void) {
    signal(SIGINT, handle_signal);
    signal(SIGTERM, handle_signal);

    memset(&g_ctx, 0, sizeof(g_ctx));
    pthread_mutex_init(&g_ctx.lock, NULL);
    g_ctx.cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
    g_ctx.d_m = 60.0f;
    g_ctx.v_ego = 25.0f;
    g_ctx.v_lead = 25.0f;
    g_ctx.mu_road = 0.85f;
    g_ctx.eta_pad = 1.0f;
    g_ctx.mass_ratio = 1.0f;
    g_ctx.fsm_state = FSM_FAILSAFE_OVERRIDE;
    g_ctx.last_reason = REASON_AOI_BREACH;

    /* Initialize QNX slog2 lock-free ring buffer logging */
    slog2_buffer_set_config_t scfg;
    memset(&scfg, 0, sizeof(scfg));
    scfg.num_buffers = 1;
    scfg.verbosity_level = SLOG2_INFO;
    scfg.buffer_set_name = "aeb_guard";
    scfg.buffer_config[0].buffer_name = "ismr";
    scfg.buffer_config[0].num_pages = 4;
    if (slog2_register(&scfg, &g_ctx.slog_buf, 0) != 0) {
        g_ctx.slog_buf = NULL;
    }

    /* Elevate to real-time SCHED_FIFO priority 40 */
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = 40;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0) {
        fprintf(stderr, "[aeb_guard] Warning: SCHED_FIFO prio 40 failed: %s\n", strerror(errno));
    }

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

    iofunc_attr_t attr;
    iofunc_attr_init(&attr, S_IFCHR | 0666, NULL, NULL);

    if (resmgr_attach(dpp, &rattr, AEB_GUARD_DEV_PATH, _FTYPE_ANY, 0, &cfuncs, &ifuncs, &attr) == -1) {
        perror("resmgr_attach");
        return EXIT_FAILURE;
    }

    /* Attach 100 Hz (10 ms) periodic timer pulse */
    int pulse_code = pulse_attach(dpp, MSG_FLAG_ALLOC_PULSE, 0, timer_pulse_handler, NULL);
    if (pulse_code == -1) {
        perror("pulse_attach");
        return EXIT_FAILURE;
    }

    int coid = message_connect(dpp, MSG_FLAG_SIDE_CHANNEL);
    if (coid == -1) {
        perror("message_connect");
        return EXIT_FAILURE;
    }

    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, coid, 40, pulse_code, 0);

    timer_t tid;
    if (timer_create(CLOCK_MONOTONIC, &ev, &tid) == -1) {
        perror("timer_create");
        return EXIT_FAILURE;
    }

    struct itimerspec its;
    its.it_value.tv_sec = 0;
    its.it_value.tv_nsec = LOOP_PERIOD_NS;
    its.it_interval.tv_sec = 0;
    its.it_interval.tv_nsec = LOOP_PERIOD_NS;
    if (timer_settime(tid, 0, &its, NULL) == -1) {
        perror("timer_settime");
        return EXIT_FAILURE;
    }

    printf("[aeb_guard] QNX 8.0 Safety Resource Manager active at %s (100 Hz, SCHED_FIFO prio 40, cps=%llu)\n",
           AEB_GUARD_DEV_PATH, (unsigned long long)g_ctx.cps);
    fflush(stdout);

    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    while (g_running) {
        if ((ctp = dispatch_block(ctp)) == NULL) {
            if (errno == EINTR) continue;
            break;
        }
        dispatch_handler(ctp);
    }

    timer_delete(tid);
    printf("[aeb_guard] Shutdown cleanly after %llu ticks (max_jitter=%.2f us).\n",
           (unsigned long long)g_ctx.tick_count, g_ctx.max_jitter_us);
    return EXIT_SUCCESS;
}
