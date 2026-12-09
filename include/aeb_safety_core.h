/*
 * QNX AEB-Guard: Pure C99 Deterministic Safety Core (OS-Independent TCB Logic)
 *
 * Shared single source of truth between:
 *  - QNX 8.0 real-time safety kernel (src/aeb_guard.c, SCHED_FIFO prio 40)
 *  - Host C99 unit & fault-injection test suite (tests/test_aeb_safety.c)
 *
 * Contains zero OS/POSIX/QNX dependencies:
 *  - Closed-form Asymmetric Delay-Aware 1D Control Barrier Function (CBF)
 *  - Velocity-adaptive Age-of-Information (AoI) freshness shield
 *  - offsetof-guarded IPC checksum & numeric/OOD/hallucination verification
 *  - 3-State Synergistic Reverse-Switching Simplex FSM (and Classical Latching mode)
 */

#ifndef AEB_SAFETY_CORE_H
#define AEB_SAFETY_CORE_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "aeb_proto.h"

#define AEB_LOOP_PERIOD_NS          10000000L /* 10 ms = 100 Hz */
#define AEB_LOOP_PERIOD_US          10000.0
#define AEB_GRAVITY_MPS2            9.80665f
#define AEB_D_MIN_SAFE_M            2.5f
#define AEB_H_WARN_M                6.0f
#define AEB_H_CRIT_M                0.0f
#define AEB_H_REENTER_M             (AEB_H_WARN_M + 2.0f) /* Hysteresis band */
#define AEB_CBF_GAMMA               1.2f
#define AEB_ACTUATOR_DELAY_S        0.030f
#define AEB_RECOVERY_DEADLINE_TICKS 3u   /* 30 ms bounded recovery transient (Shojaei 2026) */
#define AEB_REENTER_HEALTHY_TICKS   20u  /* 200 ms healthy streak before reverse switch */
#define AEB_BLEND_RAMP_TICKS        5u   /* 50 ms smooth reverse-switch ramp */
#define AEB_OOD_Z_THRESH            3.5f

typedef struct {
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

    /* RTAEval tick counters */
    uint64_t tick_count;
    uint64_t ai_nominal_ticks;
    uint64_t blend_ticks;
    uint64_t failsafe_ticks;
} aeb_safety_state_t;

typedef struct {
    bool              transitioned;
    aeb_fsm_state_t   prev_state;
    aeb_fsm_state_t   new_state;
    aeb_reason_code_t reason;
    float             h_cbf;
    float             a_safe;
    float             a_applied;
    float             blend_alpha;
    float             aoi_ms;
    float             aoi_budget_ms;
} aeb_step_result_t;

static inline float aeb_clampf(float x, float lo, float hi) {
    if (isnan(x)) return lo;
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/* Guarantee RFC 8259 compliant JSON even when BITFLIP injects NaN/Inf into AI fields */
static inline float aeb_safe_json_f(float x, float fallback) {
    return isfinite(x) ? x : fallback;
}

const char *aeb_fsm_name(aeb_fsm_state_t s);
const char *aeb_reason_name(aeb_reason_code_t r);
const char *aeb_fault_name(uint32_t f);

void aeb_safety_init(aeb_safety_state_t *s, uint64_t cps, bool latching_mode);
void aeb_safety_reset_metrics(aeb_safety_state_t *s);

/* Compute and verify offsetof-guarded FNV-1a checksum for aeb_ai_report_msg_t */
uint32_t aeb_compute_ai_report_crc(const aeb_ai_report_msg_t *msg);
bool aeb_verify_ai_report_crc(const aeb_ai_report_msg_t *msg);

/* Ingest synchronous IPC messages into safety state (returns false if magic invalid) */
bool aeb_safety_ingest_ai(aeb_safety_state_t *s, const aeb_ai_report_msg_t *msg,
                          uint64_t now_cyc, double *out_ipc_us);
bool aeb_safety_ingest_sim(aeb_safety_state_t *s, const aeb_sim_state_msg_t *msg);

/* Execute one 100 Hz deterministic safety step (O(1), zero dynamic allocation) */
aeb_step_result_t aeb_safety_step(aeb_safety_state_t *s, uint64_t now_cyc);

#endif /* AEB_SAFETY_CORE_H */
