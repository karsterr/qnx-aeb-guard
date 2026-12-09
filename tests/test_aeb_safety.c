/*
 * QNX AEB-Guard: Host C99 Unit & Fault-Injection Test Suite (ASan + UBSan)
 *
 * Tests the exact same pure C99 safety kernel (src/aeb_safety_core.c) and
 * C99 MLP perception inference (include/aeb_mlp.h + include/ai_weights.h)
 * compiled into the QNX 8.0 target binaries.
 */

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "aeb_mlp.h"
#include "aeb_proto.h"
#include "aeb_safety_core.h"

#define CPS_1GHZ 1000000000ULL
#define MS_TO_CYC(ms) ((uint64_t)((ms) * 1000000.0))

static int g_tests_run = 0;
static int g_tests_failed = 0;

#define ASSERT_TRUE(cond)                                                     \
    do {                                                                      \
        if (!(cond)) {                                                        \
            fprintf(stderr, "  FAIL [%s:%d]: %s\n", __func__, __LINE__, #cond); \
            return false;                                                     \
        }                                                                     \
    } while (0)

#define ASSERT_NEAR(actual, expected, tol)                                    \
    do {                                                                      \
        double _a = (double)(actual);                                         \
        double _e = (double)(expected);                                       \
        double _t = (double)(tol);                                            \
        if (!isfinite(_a) || fabs(_a - _e) > _t) {                            \
            fprintf(stderr, "  FAIL [%s:%d]: %s=%.6f expected %.6f (+/- %.6f)\n", \
                    __func__, __LINE__, #actual, _a, _e, _t);                 \
            return false;                                                     \
        }                                                                     \
    } while (0)

static aeb_ai_report_msg_t make_ai_msg(uint64_t seq, uint64_t ts_cyc, int32_t pid,
                                       float risk, float accel, float ood) {
    aeb_ai_report_msg_t m;
    memset(&m, 0, sizeof(m));
    m.type = AEB_MSG_AI_REPORT;
    m.version = AEB_PROTO_VERSION;
    m.magic = AEB_PROTO_MAGIC;
    m.seq = seq;
    m.timestamp_cyc = ts_cyc;
    m.ai_pid = pid;
    m.risk_score = risk;
    m.accel_cmd = accel;
    m.ood_zscore = ood;
    m.crc32 = aeb_compute_ai_report_crc(&m);
    return m;
}

static aeb_sim_state_msg_t make_sim_msg(uint64_t tick, uint32_t sc, float d_m,
                                        float v_ego, float v_lead,
                                        float mu, float eta, float mr) {
    aeb_sim_state_msg_t m;
    memset(&m, 0, sizeof(m));
    m.type = AEB_MSG_SIM_STATE;
    m.version = AEB_PROTO_VERSION;
    m.magic = AEB_PROTO_MAGIC;
    m.tick = tick;
    m.scenario_id = sc;
    m.collision_flag = 0u;
    m.distance_m = d_m;
    m.ego_speed_mps = v_ego;
    m.lead_speed_mps = v_lead;
    m.mu_road = mu;
    m.eta_pad = eta;
    m.mass_ratio = mr;
    return m;
}

/* Bring an initialized safety context into healthy AI_NOMINAL state at time *t_cyc */
static void prime_nominal(aeb_safety_state_t *s, uint64_t *t_cyc) {
    aeb_safety_init(s, CPS_1GHZ, false);
    s->d_m = 72.0f;
    s->v_ego = 25.0f;
    s->v_lead = 25.0f;
    s->mu_road = 0.85f;
    s->eta_pad = 1.0f;
    s->mass_ratio = 1.0f;

    *t_cyc = MS_TO_CYC(1000.0);
    /* Run through 20 healthy ticks + 5 ramp ticks to reach AI_NOMINAL cleanly */
    for (uint32_t i = 0; i < 30u; i++) {
        *t_cyc += MS_TO_CYC(10.0);
        aeb_ai_report_msg_t ai = make_ai_msg(i + 1u, *t_cyc - MS_TO_CYC(1.0), 1001, 0.05f, 0.0f, 0.5f);
        aeb_safety_ingest_ai(s, &ai, *t_cyc, NULL);
        aeb_safety_step(s, *t_cyc);
    }
}

/* --- 1. Cold-Start & Initialization --- */

static bool test_cold_start_failsafe(void) {
    aeb_safety_state_t s;
    aeb_safety_init(&s, CPS_1GHZ, false);
    ASSERT_TRUE(s.fsm_state == FSM_FAILSAFE_OVERRIDE);
    ASSERT_TRUE(s.last_reason == REASON_AOI_BREACH);

    aeb_step_result_t r = aeb_safety_step(&s, MS_TO_CYC(100.0));
    ASSERT_TRUE(r.new_state == FSM_FAILSAFE_OVERRIDE);
    ASSERT_NEAR(r.aoi_ms, 999.0f, 1e-3f);
    ASSERT_NEAR(r.blend_alpha, 0.0f, 1e-6f);
    ASSERT_TRUE(isfinite(r.a_applied));
    return true;
}

static bool test_zero_cps_fallback(void) {
    aeb_safety_state_t s;
    aeb_safety_init(&s, 0u, false);
    ASSERT_TRUE(s.cps == 1000000000ULL);
    aeb_step_result_t r = aeb_safety_step(&s, MS_TO_CYC(50.0));
    ASSERT_TRUE(isfinite(r.aoi_ms));
    ASSERT_TRUE(isfinite(r.h_cbf));
    return true;
}

static bool test_reset_metrics_cold_vs_warm(void) {
    aeb_safety_state_t s;
    aeb_safety_init(&s, CPS_1GHZ, false);
    aeb_safety_reset_metrics(&s);
    /* Before any AI packet, reset keeps failsafe */
    ASSERT_TRUE(s.fsm_state == FSM_FAILSAFE_OVERRIDE);
    ASSERT_TRUE(s.last_reason == REASON_AOI_BREACH);

    uint64_t t = MS_TO_CYC(100.0);
    aeb_ai_report_msg_t ai = make_ai_msg(1, t - MS_TO_CYC(1.0), 42, 0.05f, 0.0f, 0.4f);
    ASSERT_TRUE(aeb_safety_ingest_ai(&s, &ai, t, NULL));
    aeb_safety_reset_metrics(&s);
    ASSERT_TRUE(s.fsm_state == FSM_AI_NOMINAL);
    ASSERT_TRUE(s.last_reason == REASON_NONE);
    return true;
}

/* --- 2. Checksum / CRC & Protocol Integrity --- */

static bool test_crc_valid_and_null_guard(void) {
    ASSERT_TRUE(aeb_checksum32(NULL, 16u) == 0u);
    ASSERT_TRUE(aeb_compute_ai_report_crc(NULL) == 0u);
    ASSERT_TRUE(!aeb_verify_ai_report_crc(NULL));

    aeb_ai_report_msg_t m = make_ai_msg(7u, MS_TO_CYC(500.0), 1234, 0.25f, -1.5f, 0.9f);
    ASSERT_TRUE(aeb_verify_ai_report_crc(&m));
    ASSERT_TRUE(offsetof(aeb_ai_report_msg_t, crc32) == 40u);
    return true;
}

static bool test_crc_bitflip_triggers_failsafe(void) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);
    ASSERT_TRUE(s.fsm_state == FSM_AI_NOMINAL);

    t += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t m = make_ai_msg(99u, t - MS_TO_CYC(1.0), 1001, 0.1f, -0.5f, 0.5f);
    /* Corrupt one bit in payload after CRC calculation */
    m.accel_cmd = -0.51f;
    ASSERT_TRUE(!aeb_verify_ai_report_crc(&m));

    double ipc_us = 0.0;
    ASSERT_TRUE(aeb_safety_ingest_ai(&s, &m, t, &ipc_us));
    ASSERT_TRUE(s.ai_crc_bad);
    ASSERT_NEAR(ipc_us, 1000.0, 1.0);

    aeb_step_result_t r = aeb_safety_step(&s, t);
    ASSERT_TRUE(r.new_state == FSM_FAILSAFE_OVERRIDE);
    ASSERT_TRUE(r.reason == REASON_CRC_ERROR);
    ASSERT_NEAR(r.blend_alpha, 0.0f, 1e-6f);
    return true;
}

static bool test_invalid_magic_rejected(void) {
    aeb_safety_state_t s;
    aeb_safety_init(&s, CPS_1GHZ, false);

    aeb_ai_report_msg_t ai = make_ai_msg(1, 1000, 10, 0.1f, 0.0f, 0.2f);
    ai.magic = 0xDEADBEEFu;
    ASSERT_TRUE(!aeb_safety_ingest_ai(&s, &ai, 2000, NULL));
    ASSERT_TRUE(!s.ai_seen);

    aeb_sim_state_msg_t sim = make_sim_msg(1, 1, 10.0f, 20.0f, 0.0f, 0.5f, 0.5f, 1.0f);
    sim.magic = 0xBAD00000u;
    ASSERT_TRUE(!aeb_safety_ingest_sim(&s, &sim));
    ASSERT_NEAR(s.d_m, 65.0f, 1e-4f); /* unchanged */
    return true;
}

/* --- 3. Asymmetric Delay-Aware 1D CBF --- */

static bool test_cbf_nominal_highway(void) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);

    s.d_m = 72.0f;
    s.v_ego = 27.8f;
    s.v_lead = 26.5f;
    s.mu_road = 0.85f;
    s.eta_pad = 1.00f;

    t += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t ai = make_ai_msg(100u, t - MS_TO_CYC(2.0), 1001, 0.02f, 0.35f, 0.4f);
    aeb_safety_ingest_ai(&s, &ai, t, NULL);
    aeb_step_result_t r = aeb_safety_step(&s, t);

    ASSERT_NEAR(s.a_max_eff, 0.85f * 1.00f * AEB_GRAVITY_MPS2, 0.01f);
    ASSERT_TRUE(r.h_cbf > 50.0f);
    ASSERT_TRUE(r.new_state == FSM_AI_NOMINAL);
    ASSERT_NEAR(r.a_applied, 0.35f, 1e-4f);
    return true;
}

static bool test_cbf_wet_worn_pads_asymmetric(void) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);

    /* Abdullah et al. 2024: mu=0.45, eta=0.55 => a_max_eff ~ 2.427 m/s^2, a_lead_max ~ 5.075 m/s^2 */
    s.d_m = 65.0f;
    s.v_ego = 22.2f;
    s.v_lead = 20.0f;
    s.mu_road = 0.45f;
    s.eta_pad = 0.55f;

    t += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t ai = make_ai_msg(101u, t - MS_TO_CYC(5.0), 1001, 0.60f, -2.0f, 0.6f);
    aeb_safety_ingest_ai(&s, &ai, t, NULL);
    aeb_step_result_t r = aeb_safety_step(&s, t);

    float expected_amax = 0.45f * 0.55f * AEB_GRAVITY_MPS2;
    float expected_alead = 0.45f * 1.15f * AEB_GRAVITY_MPS2;
    float tau = AEB_ACTUATOR_DELAY_S + 0.005f;
    float d_stop = (22.2f * tau + (22.2f * 22.2f) / (2.0f * expected_amax))
                   - ((20.0f * 20.0f) / (2.0f * expected_alead));
    float expected_h = 65.0f - AEB_D_MIN_SAFE_M - d_stop;

    ASSERT_NEAR(s.a_max_eff, expected_amax, 0.005f);
    ASSERT_NEAR(r.h_cbf, expected_h, 0.05f);
    /* Asymmetric braking turns 65 m headway critical (h < 0), vs >40 m margin under naive symmetric model */
    ASSERT_TRUE(r.h_cbf < 0.0f);
    ASSERT_TRUE(r.new_state == FSM_FAILSAFE_OVERRIDE);
    ASSERT_TRUE(r.reason == REASON_CBF_CRITICAL);
    return true;
}

static bool test_cbf_delay_aware_margin_shrink(void) {
    aeb_safety_state_t s1, s2;
    uint64_t t1 = 0, t2 = 0;
    prime_nominal(&s1, &t1);
    prime_nominal(&s2, &t2);

    s1.d_m = s2.d_m = 50.0f;
    s1.v_ego = s2.v_ego = 20.0f;
    s1.v_lead = s2.v_lead = 10.0f;

    t1 += MS_TO_CYC(10.0);
    t2 += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t m1 = make_ai_msg(50, t1 - MS_TO_CYC(5.0), 1001, 0.3f, -1.0f, 0.5f);
    aeb_ai_report_msg_t m2 = make_ai_msg(50, t2 - MS_TO_CYC(150.0), 1001, 0.3f, -1.0f, 0.5f);
    aeb_safety_ingest_ai(&s1, &m1, t1, NULL);
    aeb_safety_ingest_ai(&s2, &m2, t2, NULL);

    aeb_step_result_t r1 = aeb_safety_step(&s1, t1);
    aeb_step_result_t r2 = aeb_safety_step(&s2, t2);

    /* 145 ms extra AoI at 20 m/s shrinks h(x) by exact 20 * 0.145 = 2.90 m */
    ASSERT_NEAR(r1.h_cbf - r2.h_cbf, 20.0f * 0.145f, 0.02f);
    return true;
}

static bool test_cbf_warning_band_blend(void) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);

    /* Choose kinematics yielding h in (0, 6.0) */
    s.v_ego = 20.0f;
    s.v_lead = 10.0f;
    s.mu_road = 0.85f;
    s.eta_pad = 1.0f;
    s.d_m = 25.0f;

    t += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t ai = make_ai_msg(200, t - MS_TO_CYC(2.0), 1001, 0.55f, -2.5f, 0.6f);
    aeb_safety_ingest_ai(&s, &ai, t, NULL);
    aeb_step_result_t r = aeb_safety_step(&s, t);

    ASSERT_TRUE(r.h_cbf > 0.0f && r.h_cbf < AEB_H_WARN_M);
    ASSERT_TRUE(r.new_state == FSM_GUARDED_BLEND);
    ASSERT_TRUE(r.reason == REASON_CBF_WARN);
    ASSERT_TRUE(r.blend_alpha > 0.0f && r.blend_alpha < 1.0f);
    ASSERT_TRUE(r.a_safe <= 0.0f && r.a_safe >= -s.a_max_eff);
    return true;
}

static bool test_cbf_critical_forces_full_brake(void) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);

    s.d_m = 10.0f;
    s.v_ego = 25.0f;
    s.v_lead = 0.0f;

    t += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t ai = make_ai_msg(201, t - MS_TO_CYC(2.0), 1001, 0.95f, -4.0f, 0.7f);
    aeb_safety_ingest_ai(&s, &ai, t, NULL);
    aeb_step_result_t r = aeb_safety_step(&s, t);

    ASSERT_TRUE(r.h_cbf <= 0.0f);
    ASSERT_TRUE(r.new_state == FSM_FAILSAFE_OVERRIDE);
    ASSERT_TRUE(r.reason == REASON_CBF_CRITICAL);
    ASSERT_NEAR(r.blend_alpha, 0.0f, 1e-6f);
    ASSERT_NEAR(r.a_applied, -s.a_max_eff, 1e-4f);
    return true;
}

static bool test_cbf_lead_braking_more_conservative(void) {
    aeb_safety_state_t s_steady, s_braking;
    uint64_t t1 = 0, t2 = 0;
    prime_nominal(&s_steady, &t1);
    prime_nominal(&s_braking, &t2);

    s_steady.d_m = s_braking.d_m = 25.0f;
    s_steady.v_ego = s_braking.v_ego = 20.0f;
    s_steady.v_lead = s_braking.v_lead = 10.0f;
    s_steady.a_lead_est = 0.0f;
    s_braking.a_lead_est = -6.5f;

    t1 += MS_TO_CYC(10.0);
    t2 += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t m1 = make_ai_msg(51, t1 - MS_TO_CYC(2.0), 1001, 0.6f, -2.0f, 0.5f);
    aeb_ai_report_msg_t m2 = make_ai_msg(51, t2 - MS_TO_CYC(2.0), 1001, 0.6f, -2.0f, 0.5f);
    aeb_safety_ingest_ai(&s_steady, &m1, t1, NULL);
    aeb_safety_ingest_ai(&s_braking, &m2, t2, NULL);

    aeb_step_result_t r1 = aeb_safety_step(&s_steady, t1);
    aeb_step_result_t r2 = aeb_safety_step(&s_braking, t2);
    ASSERT_TRUE(r2.a_safe < r1.a_safe);
    return true;
}

/* --- 4. Velocity-Adaptive AoI Shield --- */

static bool test_aoi_velocity_adaptive_budget(void) {
    aeb_safety_state_t s;
    aeb_safety_init(&s, CPS_1GHZ, false);

    /* Low speed -> 60 ms clamp */
    s.v_ego = 2.0f;
    ASSERT_NEAR(aeb_safety_step(&s, MS_TO_CYC(10.0)).aoi_budget_ms, 60.0f, 1e-3f);

    /* Medium speed 20 m/s -> 0.60 / 20 = 30 ms */
    s.v_ego = 20.0f;
    ASSERT_NEAR(aeb_safety_step(&s, MS_TO_CYC(20.0)).aoi_budget_ms, 30.0f, 1e-3f);

    /* High speed 45 m/s -> 15 ms min clamp */
    s.v_ego = 45.0f;
    ASSERT_NEAR(aeb_safety_step(&s, MS_TO_CYC(30.0)).aoi_budget_ms, 15.0f, 1e-3f);

    /* Zero speed -> 60 ms clamp (v_eff floor = 1.0) */
    s.v_ego = 0.0f;
    ASSERT_NEAR(aeb_safety_step(&s, MS_TO_CYC(40.0)).aoi_budget_ms, 60.0f, 1e-3f);
    return true;
}

static bool test_slow_perception_recovery_deadline_escalation(void) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);

    /* Freeze AI packet timestamp so AoI grows beyond 210 ms */
    uint64_t stale_ts = t - MS_TO_CYC(210.0);
    aeb_ai_report_msg_t stale = make_ai_msg(300, stale_ts, 1001, 0.1f, 0.0f, 0.4f);
    aeb_safety_ingest_ai(&s, &stale, t, NULL);

    /* Ticks 1..3: bounded recovery transient -> GUARDED_BLEND with damped alpha */
    for (uint32_t k = 1u; k <= AEB_RECOVERY_DEADLINE_TICKS; k++) {
        t += MS_TO_CYC(10.0);
        aeb_step_result_t r = aeb_safety_step(&s, t);
        ASSERT_TRUE(r.new_state == FSM_GUARDED_BLEND);
        ASSERT_TRUE(r.blend_alpha <= 0.251f);
    }

    /* Tick 4 (> RECOVERY_DEADLINE_TICKS): escalates to FAILSAFE_OVERRIDE */
    t += MS_TO_CYC(10.0);
    aeb_step_result_t r4 = aeb_safety_step(&s, t);
    ASSERT_TRUE(r4.new_state == FSM_FAILSAFE_OVERRIDE);
    ASSERT_TRUE(r4.reason == REASON_AOI_BREACH);
    ASSERT_NEAR(r4.blend_alpha, 0.0f, 1e-6f);
    return true;
}

/* --- 5. Synergistic Reverse-Switching vs Classical Latching --- */

static bool test_transient_sigkill_absorbed_without_failsafe(void) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);
    uint64_t failsafe_before = s.failsafe_ticks;

    /* Simulate SIGKILL clearing ai_seen for 2 ticks (20 ms < 30 ms deadline) */
    s.ai_seen = false;
    for (int k = 0; k < 2; k++) {
        t += MS_TO_CYC(10.0);
        aeb_step_result_t r = aeb_safety_step(&s, t);
        ASSERT_TRUE(r.new_state == FSM_GUARDED_BLEND);
    }

    /* Watchdog respawns ai_perception with new PID and fresh packet */
    for (uint32_t k = 0; k < AEB_REENTER_HEALTHY_TICKS + AEB_BLEND_RAMP_TICKS; k++) {
        t += MS_TO_CYC(10.0);
        aeb_ai_report_msg_t ai = make_ai_msg(400u + k, t - MS_TO_CYC(1.0), 2002, 0.05f, 0.0f, 0.4f);
        aeb_safety_ingest_ai(&s, &ai, t, NULL);
        aeb_safety_step(&s, t);
    }
    ASSERT_TRUE(s.fsm_state == FSM_AI_NOMINAL);
    ASSERT_TRUE(s.failsafe_ticks == failsafe_before);
    return true;
}

static bool test_reverse_switch_20tick_hysteresis_and_50ms_ramp(void) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);

    /* Force into FAILSAFE_OVERRIDE via bit-flip */
    t += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t bad = make_ai_msg(500, t - MS_TO_CYC(1.0), 1001, 0.05f, NAN, 0.4f);
    aeb_safety_ingest_ai(&s, &bad, t, NULL);
    ASSERT_TRUE(aeb_safety_step(&s, t).new_state == FSM_FAILSAFE_OVERRIDE);

    /* 19 consecutive healthy ticks must stay in FAILSAFE_OVERRIDE */
    for (uint32_t k = 1u; k < AEB_REENTER_HEALTHY_TICKS; k++) {
        t += MS_TO_CYC(10.0);
        aeb_ai_report_msg_t ok = make_ai_msg(500u + k, t - MS_TO_CYC(1.0), 1001, 0.05f, 0.2f, 0.4f);
        aeb_safety_ingest_ai(&s, &ok, t, NULL);
        aeb_step_result_t r = aeb_safety_step(&s, t);
        ASSERT_TRUE(r.new_state == FSM_FAILSAFE_OVERRIDE);
    }

    /* Tick 20 transitions FAILSAFE_OVERRIDE -> GUARDED_BLEND with ramp alpha = 1/5 = 0.2 */
    t += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t ok20 = make_ai_msg(520u, t - MS_TO_CYC(1.0), 1001, 0.05f, 0.2f, 0.4f);
    aeb_safety_ingest_ai(&s, &ok20, t, NULL);
    aeb_step_result_t r20 = aeb_safety_step(&s, t);
    ASSERT_TRUE(r20.new_state == FSM_GUARDED_BLEND);
    ASSERT_TRUE(r20.reason == REASON_RECOVERY_COMPLETE);
    ASSERT_NEAR(r20.blend_alpha, 0.20f, 1e-4f);

    /* Next 3 ticks ramp smoothly: 0.40 -> 0.60 -> 0.80 */
    const float expected_alphas[3] = {0.40f, 0.60f, 0.80f};
    for (int i = 0; i < 3; i++) {
        t += MS_TO_CYC(10.0);
        aeb_ai_report_msg_t ok = make_ai_msg(521u + (uint64_t)i, t - MS_TO_CYC(1.0), 1001, 0.05f, 0.2f, 0.4f);
        aeb_safety_ingest_ai(&s, &ok, t, NULL);
        aeb_step_result_t r = aeb_safety_step(&s, t);
        ASSERT_TRUE(r.new_state == FSM_GUARDED_BLEND);
        ASSERT_NEAR(r.blend_alpha, expected_alphas[i], 1e-4f);
    }

    /* Final ramp tick (tick 5) reaches AI_NOMINAL with alpha = 1.0 */
    t += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t ok_final = make_ai_msg(524u, t - MS_TO_CYC(1.0), 1001, 0.05f, 0.2f, 0.4f);
    aeb_safety_ingest_ai(&s, &ok_final, t, NULL);
    aeb_step_result_t rf = aeb_safety_step(&s, t);
    ASSERT_TRUE(rf.new_state == FSM_AI_NOMINAL);
    ASSERT_TRUE(rf.reason == REASON_RECOVERY_COMPLETE);
    ASSERT_NEAR(rf.blend_alpha, 1.00f, 1e-4f);
    return true;
}

static bool test_hysteresis_deadband_prevents_chattering(void) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);

    /* Force into FAILSAFE_OVERRIDE */
    t += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t bad = make_ai_msg(600, t - MS_TO_CYC(1.0), 1001, 0.05f, NAN, 0.4f);
    aeb_safety_ingest_ai(&s, &bad, t, NULL);
    aeb_safety_step(&s, t);
    ASSERT_TRUE(s.fsm_state == FSM_FAILSAFE_OVERRIDE);

    /* Place h(x) inside deadband (6.0 < h <= 8.0): v_ego=0, v_lead=0, d_m=9.5 => h=7.0 m */
    s.v_ego = 0.0f;
    s.v_lead = 0.0f;
    s.d_m = 9.5f;

    for (uint32_t k = 0; k < 35u; k++) {
        t += MS_TO_CYC(10.0);
        aeb_ai_report_msg_t ok = make_ai_msg(601u + k, t - MS_TO_CYC(1.0), 1001, 0.05f, 0.0f, 0.4f);
        aeb_safety_ingest_ai(&s, &ok, t, NULL);
        aeb_step_result_t r = aeb_safety_step(&s, t);
        ASSERT_NEAR(r.h_cbf, 7.0f, 1e-3f);
        ASSERT_TRUE(r.new_state == FSM_FAILSAFE_OVERRIDE);
    }
    return true;
}

static bool test_latching_mode_never_reenters(void) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);
    s.latching_mode = true;

    /* Single stale tick latches permanently in LATCHING mode */
    t += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t stale = make_ai_msg(700, t - MS_TO_CYC(100.0), 1001, 0.05f, 0.0f, 0.4f);
    aeb_safety_ingest_ai(&s, &stale, t, NULL);
    ASSERT_TRUE(aeb_safety_step(&s, t).new_state == FSM_FAILSAFE_OVERRIDE);

    /* Even 50 healthy ticks at h > 50 m never reverse-switch */
    for (uint32_t k = 0; k < 50u; k++) {
        t += MS_TO_CYC(10.0);
        aeb_ai_report_msg_t ok = make_ai_msg(701u + k, t - MS_TO_CYC(1.0), 1001, 0.05f, 0.0f, 0.4f);
        aeb_safety_ingest_ai(&s, &ok, t, NULL);
        ASSERT_TRUE(aeb_safety_step(&s, t).new_state == FSM_FAILSAFE_OVERRIDE);
    }
    return true;
}

/* --- 6. Numeric Bit-Flip, NaN/Inf, OOD & Hallucination Rejection --- */

static bool test_nan_in_ai_fields_rejected(void) {
    float bad_vals[3][3] = {
        {0.1f, NAN, 0.5f},
        {NAN, -1.0f, 0.5f},
        {0.1f, -1.0f, NAN}
    };
    for (int i = 0; i < 3; i++) {
        aeb_safety_state_t s;
        uint64_t t = 0;
        prime_nominal(&s, &t);

        t += MS_TO_CYC(10.0);
        aeb_ai_report_msg_t m = make_ai_msg(800u + (uint64_t)i, t - MS_TO_CYC(1.0), 1001,
                                            bad_vals[i][0], bad_vals[i][1], bad_vals[i][2]);
        aeb_safety_ingest_ai(&s, &m, t, NULL);
        aeb_step_result_t r = aeb_safety_step(&s, t);
        ASSERT_TRUE(r.new_state == FSM_FAILSAFE_OVERRIDE);
        ASSERT_TRUE(r.reason == REASON_BITFLIP_NUMERIC);
        ASSERT_TRUE(isfinite(r.a_applied));
    }
    return true;
}

static bool test_inf_and_out_of_range_ai_rejected(void) {
    float cases[6][3] = {
        {0.1f, (float)INFINITY, 0.5f},
        {0.1f, (float)(-INFINITY), 0.5f},
        {0.1f, -11.0f, 0.5f},
        {0.1f, 5.0f, 0.5f},
        {1.2f, -0.5f, 0.5f},
        {0.1f, -0.5f, -0.1f}
    };
    for (int i = 0; i < 6; i++) {
        aeb_safety_state_t s;
        uint64_t t = 0;
        prime_nominal(&s, &t);

        t += MS_TO_CYC(10.0);
        aeb_ai_report_msg_t m = make_ai_msg(820u + (uint64_t)i, t - MS_TO_CYC(1.0), 1001,
                                            cases[i][0], cases[i][1], cases[i][2]);
        aeb_safety_ingest_ai(&s, &m, t, NULL);
        aeb_step_result_t r = aeb_safety_step(&s, t);
        ASSERT_TRUE(r.new_state == FSM_FAILSAFE_OVERRIDE);
        ASSERT_TRUE(r.reason == REASON_BITFLIP_NUMERIC);
    }
    return true;
}

static bool test_hallucination_near_hazard_rejected(void) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);

    /* Imminent obstacle: TTC = 20 / 13.9 = 1.44 s < 2.5 s, but AI claims clear road */
    s.d_m = 20.0f;
    s.v_ego = 13.9f;
    s.v_lead = 0.0f;

    t += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t hal = make_ai_msg(850, t - MS_TO_CYC(1.0), 1001, 0.01f, 0.80f, 0.6f);
    aeb_safety_ingest_ai(&s, &hal, t, NULL);
    aeb_step_result_t r = aeb_safety_step(&s, t);

    ASSERT_TRUE(r.new_state == FSM_FAILSAFE_OVERRIDE);
    ASSERT_TRUE(r.reason == REASON_HALLUCINATION);
    ASSERT_NEAR(r.blend_alpha, 0.0f, 1e-6f);
    return true;
}

static bool test_ood_high_bounded_then_failsafe(void) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);

    for (uint32_t k = 1u; k <= 4u; k++) {
        t += MS_TO_CYC(10.0);
        aeb_ai_report_msg_t m = make_ai_msg(860u + k, t - MS_TO_CYC(1.0), 1001, 0.1f, -0.2f, 4.2f);
        aeb_safety_ingest_ai(&s, &m, t, NULL);
        aeb_step_result_t r = aeb_safety_step(&s, t);
        if (k <= AEB_RECOVERY_DEADLINE_TICKS) {
            ASSERT_TRUE(r.new_state == FSM_GUARDED_BLEND);
        } else {
            ASSERT_TRUE(r.new_state == FSM_FAILSAFE_OVERRIDE);
            ASSERT_TRUE(r.reason == REASON_OOD_HIGH);
        }
    }
    return true;
}

static bool test_safe_json_and_name_helpers(void) {
    ASSERT_NEAR(aeb_safe_json_f(3.25f, -1.0f), 3.25f, 1e-6f);
    ASSERT_NEAR(aeb_safe_json_f(NAN, -1.0f), -1.0f, 1e-6f);
    ASSERT_NEAR(aeb_safe_json_f((float)INFINITY, 0.0f), 0.0f, 1e-6f);
    ASSERT_NEAR(aeb_safe_json_f((float)(-INFINITY), 0.0f), 0.0f, 1e-6f);
    ASSERT_TRUE(strcmp(aeb_fsm_name(FSM_AI_NOMINAL), "AI_NOMINAL") == 0);
    ASSERT_TRUE(strcmp(aeb_reason_name(REASON_CRC_ERROR), "CRC_ERROR") == 0);
    ASSERT_TRUE(strcmp(aeb_fault_name(FAULT_SLOW_PERCEPTION), "SLOW_PERCEPTION") == 0);
    return true;
}

/* --- 7. Extreme & Adversarial Sensor Edge Cases --- */

static bool test_nan_sensor_inputs_force_failsafe(void) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);

    s.d_m = NAN;
    t += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t ok = make_ai_msg(900, t - MS_TO_CYC(1.0), 1001, 0.05f, 0.0f, 0.4f);
    aeb_safety_ingest_ai(&s, &ok, t, NULL);
    aeb_step_result_t r = aeb_safety_step(&s, t);

    ASSERT_TRUE(r.new_state == FSM_FAILSAFE_OVERRIDE);
    ASSERT_TRUE(r.reason == REASON_CBF_CRITICAL);
    ASSERT_TRUE(isfinite(r.h_cbf) && r.h_cbf <= 0.0f);
    ASSERT_NEAR(r.a_applied, -s.a_max_eff, 1e-4f);
    return true;
}

static bool test_negative_velocity_does_not_shrink_dstop(void) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);

    /* Negative lead velocity (e.g., oncoming or corrupted sign) must NOT reduce stopping distance */
    s.d_m = 40.0f;
    s.v_ego = 20.0f;
    s.v_lead = -15.0f;
    t += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t ok = make_ai_msg(910, t - MS_TO_CYC(2.0), 1001, 0.5f, -3.0f, 0.5f);
    aeb_safety_ingest_ai(&s, &ok, t, NULL);
    aeb_step_result_t r_neg = aeb_safety_step(&s, t);

    aeb_safety_state_t s0;
    uint64_t t0 = 0;
    prime_nominal(&s0, &t0);
    s0.d_m = 40.0f;
    s0.v_ego = 20.0f;
    s0.v_lead = 0.0f;
    t0 += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t ok0 = make_ai_msg(910, t0 - MS_TO_CYC(2.0), 1001, 0.5f, -3.0f, 0.5f);
    aeb_safety_ingest_ai(&s0, &ok0, t0, NULL);
    aeb_step_result_t r_zero = aeb_safety_step(&s0, t0);

    ASSERT_NEAR(r_neg.h_cbf, r_zero.h_cbf, 1e-4f);
    ASSERT_TRUE(isfinite(r_neg.a_applied));
    return true;
}

static bool test_negative_and_zero_distance_failsafe(void) {
    float dists[2] = {0.0f, -3.5f};
    for (int i = 0; i < 2; i++) {
        aeb_safety_state_t s;
        uint64_t t = 0;
        prime_nominal(&s, &t);
        s.d_m = dists[i];
        s.v_ego = 10.0f;
        s.v_lead = 0.0f;
        t += MS_TO_CYC(10.0);
        aeb_ai_report_msg_t ok = make_ai_msg(920u + (uint64_t)i, t - MS_TO_CYC(1.0), 1001, 0.9f, -5.0f, 0.5f);
        aeb_safety_ingest_ai(&s, &ok, t, NULL);
        aeb_step_result_t r = aeb_safety_step(&s, t);
        ASSERT_TRUE(r.new_state == FSM_FAILSAFE_OVERRIDE);
        ASSERT_TRUE(r.h_cbf <= -AEB_D_MIN_SAFE_M);
        ASSERT_NEAR(r.a_applied, -s.a_max_eff, 1e-4f);
    }
    return true;
}

static bool test_corrupt_adhesion_and_pad_params_conservative(void) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);

    s.mu_road = NAN;
    s.eta_pad = 0.0f;
    s.mass_ratio = -2.0f;
    t += MS_TO_CYC(10.0);
    aeb_ai_report_msg_t ok = make_ai_msg(930, t - MS_TO_CYC(1.0), 1001, 0.3f, -1.0f, 0.4f);
    aeb_safety_ingest_ai(&s, &ok, t, NULL);
    aeb_step_result_t r = aeb_safety_step(&s, t);

    ASSERT_NEAR(s.a_max_eff, 1.5f, 1e-4f);
    ASSERT_TRUE(isfinite(r.h_cbf));
    ASSERT_TRUE(isfinite(r.a_applied));
    return true;
}

static bool test_scenario_reset_gating_ignores_stale_ticks(void) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);

    s.requested_scenario = SCENARIO_WET_WORN_PADS;
    s.awaiting_sim_reset = true;

    /* Stale tick from scenario 1 must be ignored */
    aeb_sim_state_msg_t stale = make_sim_msg(150, SCENARIO_HIGHWAY_CUTIN, 5.0f, 12.0f, 0.0f, 0.85f, 1.0f, 1.0f);
    ASSERT_TRUE(aeb_safety_ingest_sim(&s, &stale));
    ASSERT_TRUE(s.awaiting_sim_reset);
    ASSERT_NEAR(s.d_m, 72.0f, 1e-3f);

    /* Matching tick=0 for scenario 2 clears awaiting_sim_reset */
    aeb_sim_state_msg_t fresh = make_sim_msg(0, SCENARIO_WET_WORN_PADS, 95.0f, 22.2f, 20.0f, 0.45f, 0.55f, 1.0f);
    ASSERT_TRUE(aeb_safety_ingest_sim(&s, &fresh));
    ASSERT_TRUE(!s.awaiting_sim_reset);
    ASSERT_TRUE(s.scenario_id == SCENARIO_WET_WORN_PADS);
    ASSERT_NEAR(s.d_m, 95.0f, 1e-3f);
    return true;
}

/* --- 8. Pure C99 MLP & Closed-Loop Scenarios --- */

static bool test_mlp_safe_highway_cruise(void) {
    float feats[AI_IN_DIM];
    aeb_mlp_build_features(75.0f, 25.0f, 25.0f, 0.85f, 1.0f, feats);
    float risk = 0.0f, accel = 0.0f, ood = 0.0f;
    aeb_mlp_infer(feats, &risk, &accel, &ood);

    ASSERT_TRUE(isfinite(risk) && isfinite(accel) && isfinite(ood));
    ASSERT_TRUE(risk >= 0.0f && risk < 0.25f);
    ASSERT_TRUE(ood >= 0.0f && ood < 2.0f);
    return true;
}

static bool test_mlp_imminent_hazard_brakes(void) {
    float feats[AI_IN_DIM];
    aeb_mlp_build_features(8.0f, 25.0f, 0.0f, 0.45f, 0.55f, feats);
    float risk = 0.0f, accel = 0.0f, ood = 0.0f;
    aeb_mlp_infer(feats, &risk, &accel, &ood);

    ASSERT_TRUE(isfinite(risk) && isfinite(accel) && isfinite(ood));
    ASSERT_TRUE(risk > 0.75f && risk <= 1.0f);
    ASSERT_TRUE(accel < -2.0f);
    return true;
}

static bool test_mlp_ood_extreme_input_flagged(void) {
    float feats[AI_IN_DIM];
    aeb_mlp_build_features(500.0f, 120.0f, 0.0f, 0.85f, 1.0f, feats);
    float risk = 0.0f, accel = 0.0f, ood = 0.0f;
    aeb_mlp_infer(feats, &risk, &accel, &ood);

    ASSERT_TRUE(isfinite(ood));
    ASSERT_TRUE(ood > AEB_OOD_Z_THRESH);
    return true;
}

/* Closed-loop 100 Hz simulation helper using exact MLP + Safety Core */
static bool run_closed_loop_scenario(uint32_t scenario_id, aeb_fault_type_t fault) {
    aeb_safety_state_t s;
    uint64_t t = 0;
    prime_nominal(&s, &t);

    float d_m = 72.0f, v_ego = 27.8f, v_lead = 26.5f, mu = 0.85f, eta = 1.0f;
    if (scenario_id == SCENARIO_WET_WORN_PADS) {
        d_m = 95.0f; v_ego = 22.2f; v_lead = 20.0f; mu = 0.45f; eta = 0.55f;
    } else if (scenario_id == SCENARIO_URBAN_PEDESTRIAN) {
        d_m = 55.0f; v_ego = 13.9f; v_lead = 13.9f; mu = 0.80f; eta = 0.95f;
    }

    s.scenario_id = scenario_id;
    s.d_m = d_m; s.v_ego = v_ego; s.v_lead = v_lead;
    s.mu_road = mu; s.eta_pad = eta;
    s.prev_sim_tick = 0;
    s.prev_sim_v_lead = v_lead;
    s.a_lead_est = 0.0f;

    float min_d = d_m;
    const float dt = 0.010f;
    uint64_t last_ai_ts = t;

    for (uint32_t tick = 0u; tick < 1200u; tick++) {
        float sim_t = (float)tick * dt;
        if (scenario_id == SCENARIO_HIGHWAY_CUTIN && sim_t >= 1.5f && v_lead > 0.0f) {
            v_lead = fmaxf(0.0f, v_lead - 6.5f * dt);
        } else if (scenario_id == SCENARIO_WET_WORN_PADS && sim_t >= 1.0f && v_lead > 0.0f) {
            v_lead = fmaxf(0.0f, v_lead - 5.0f * dt);
        } else if (scenario_id == SCENARIO_URBAN_PEDESTRIAN && tick == 150u) {
            d_m = 24.0f;
            v_lead = 0.0f;
        }

        aeb_sim_state_msg_t sm = make_sim_msg(tick, scenario_id, d_m, v_ego, v_lead, mu, eta, 1.0f);
        aeb_safety_ingest_sim(&s, &sm);

        t += MS_TO_CYC(10.0);

        /* Run AI perception (with optional fault injection) */
        bool send_ai = true;
        uint64_t ai_ts = t - MS_TO_CYC(1.0);
        if (fault == FAULT_SLOW_PERCEPTION && tick >= 100u) {
            /* Update only every 22 ticks with stale timestamp */
            send_ai = ((tick % 22u) == 0u);
            ai_ts = last_ai_ts;
        }
        if (send_ai) {
            float feats[AI_IN_DIM];
            aeb_mlp_build_features(d_m, v_ego, v_lead, mu, eta, feats);
            float risk = 0.0f, accel = 0.0f, ood = 0.0f;
            aeb_mlp_infer(feats, &risk, &accel, &ood);
            if (fault == FAULT_BITFLIP_HALLUCINATION && tick >= 100u) {
                if ((tick % 5u) == 0u) {
                    accel = NAN;
                } else {
                    risk = 0.01f;
                    accel = 0.80f;
                }
            }
            aeb_ai_report_msg_t am = make_ai_msg(tick + 100u, ai_ts, 1001, risk, accel, ood);
            aeb_safety_ingest_ai(&s, &am, t, NULL);
            last_ai_ts = t;
        }

        aeb_step_result_t r = aeb_safety_step(&s, t);
        ASSERT_TRUE(isfinite(r.a_applied));

        float a_phys_max = mu * eta * AEB_GRAVITY_MPS2;
        float a = aeb_clampf(r.a_applied, -a_phys_max, 2.5f);
        v_ego = fmaxf(0.0f, v_ego + a * dt);
        d_m += (v_lead - v_ego) * dt;
        if (d_m < min_d) min_d = d_m;
        if (v_ego <= 0.05f && v_lead <= 0.05f && tick > 180u) break;
    }

    ASSERT_TRUE(min_d >= 2.40f);
    return true;
}

static bool test_closed_loop_sc1_highway_nominal(void) {
    return run_closed_loop_scenario(SCENARIO_HIGHWAY_CUTIN, FAULT_CLEAR);
}

static bool test_closed_loop_sc2_wet_worn_nominal(void) {
    return run_closed_loop_scenario(SCENARIO_WET_WORN_PADS, FAULT_CLEAR);
}

static bool test_closed_loop_sc3_urban_pedestrian_nominal(void) {
    return run_closed_loop_scenario(SCENARIO_URBAN_PEDESTRIAN, FAULT_CLEAR);
}

static bool test_closed_loop_sc2_wet_slow_perception(void) {
    return run_closed_loop_scenario(SCENARIO_WET_WORN_PADS, FAULT_SLOW_PERCEPTION);
}

static bool test_closed_loop_sc2_wet_bitflip_hallucination(void) {
    return run_closed_loop_scenario(SCENARIO_WET_WORN_PADS, FAULT_BITFLIP_HALLUCINATION);
}

static bool test_closed_loop_sc3_pedestrian_bitflip(void) {
    return run_closed_loop_scenario(SCENARIO_URBAN_PEDESTRIAN, FAULT_BITFLIP_HALLUCINATION);
}

typedef struct {
    const char *name;
    bool (*fn)(void);
} test_case_t;

int main(void) {
    const test_case_t suite[] = {
        {"cold_start_failsafe", test_cold_start_failsafe},
        {"zero_cps_fallback", test_zero_cps_fallback},
        {"reset_metrics_cold_vs_warm", test_reset_metrics_cold_vs_warm},
        {"crc_valid_and_null_guard", test_crc_valid_and_null_guard},
        {"crc_bitflip_triggers_failsafe", test_crc_bitflip_triggers_failsafe},
        {"invalid_magic_rejected", test_invalid_magic_rejected},
        {"cbf_nominal_highway", test_cbf_nominal_highway},
        {"cbf_wet_worn_pads_asymmetric", test_cbf_wet_worn_pads_asymmetric},
        {"cbf_delay_aware_margin_shrink", test_cbf_delay_aware_margin_shrink},
        {"cbf_warning_band_blend", test_cbf_warning_band_blend},
        {"cbf_critical_forces_full_brake", test_cbf_critical_forces_full_brake},
        {"cbf_lead_braking_more_conservative", test_cbf_lead_braking_more_conservative},
        {"aoi_velocity_adaptive_budget", test_aoi_velocity_adaptive_budget},
        {"slow_perception_recovery_deadline_escalation", test_slow_perception_recovery_deadline_escalation},
        {"transient_sigkill_absorbed_without_failsafe", test_transient_sigkill_absorbed_without_failsafe},
        {"reverse_switch_20tick_hysteresis_and_50ms_ramp", test_reverse_switch_20tick_hysteresis_and_50ms_ramp},
        {"hysteresis_deadband_prevents_chattering", test_hysteresis_deadband_prevents_chattering},
        {"latching_mode_never_reenters", test_latching_mode_never_reenters},
        {"nan_in_ai_fields_rejected", test_nan_in_ai_fields_rejected},
        {"inf_and_out_of_range_ai_rejected", test_inf_and_out_of_range_ai_rejected},
        {"hallucination_near_hazard_rejected", test_hallucination_near_hazard_rejected},
        {"ood_high_bounded_then_failsafe", test_ood_high_bounded_then_failsafe},
        {"safe_json_and_name_helpers", test_safe_json_and_name_helpers},
        {"nan_sensor_inputs_force_failsafe", test_nan_sensor_inputs_force_failsafe},
        {"negative_velocity_does_not_shrink_dstop", test_negative_velocity_does_not_shrink_dstop},
        {"negative_and_zero_distance_failsafe", test_negative_and_zero_distance_failsafe},
        {"corrupt_adhesion_and_pad_params_conservative", test_corrupt_adhesion_and_pad_params_conservative},
        {"scenario_reset_gating_ignores_stale_ticks", test_scenario_reset_gating_ignores_stale_ticks},
        {"mlp_safe_highway_cruise", test_mlp_safe_highway_cruise},
        {"mlp_imminent_hazard_brakes", test_mlp_imminent_hazard_brakes},
        {"mlp_ood_extreme_input_flagged", test_mlp_ood_extreme_input_flagged},
        {"closed_loop_sc1_highway_nominal", test_closed_loop_sc1_highway_nominal},
        {"closed_loop_sc2_wet_worn_nominal", test_closed_loop_sc2_wet_worn_nominal},
        {"closed_loop_sc3_urban_pedestrian_nominal", test_closed_loop_sc3_urban_pedestrian_nominal},
        {"closed_loop_sc2_wet_slow_perception", test_closed_loop_sc2_wet_slow_perception},
        {"closed_loop_sc2_wet_bitflip_hallucination", test_closed_loop_sc2_wet_bitflip_hallucination},
        {"closed_loop_sc3_pedestrian_bitflip", test_closed_loop_sc3_pedestrian_bitflip},
    };

    const size_t n = sizeof(suite) / sizeof(suite[0]);
    printf("Running %zu QNX AEB-Guard C99 safety unit & fault-injection tests...\n", n);
    for (size_t i = 0; i < n; i++) {
        g_tests_run++;
        bool ok = suite[i].fn();
        if (ok) {
            printf("  [PASS] %02zu/%zu %s\n", i + 1, n, suite[i].name);
        } else {
            g_tests_failed++;
            printf("  [FAIL] %02zu/%zu %s\n", i + 1, n, suite[i].name);
        }
    }

    printf("\nSummary: %d/%d passed, %d failed.\n",
           g_tests_run - g_tests_failed, g_tests_run, g_tests_failed);
    return (g_tests_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}
