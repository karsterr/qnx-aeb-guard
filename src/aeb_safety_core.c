/*
 * QNX AEB-Guard: Pure C99 Deterministic Safety Core Implementation
 *
 * Compiled into both:
 *  - QNX 8.0 target binary (aeb_guard via qcc)
 *  - Host C99 ASan/UBSan test suite (tests/test_aeb_safety.c via gcc -std=c99)
 */

#include "aeb_safety_core.h"

#include <string.h>

const char *aeb_fsm_name(aeb_fsm_state_t s) {
    switch (s) {
        case FSM_AI_NOMINAL:        return "AI_NOMINAL";
        case FSM_GUARDED_BLEND:     return "GUARDED_BLEND";
        case FSM_FAILSAFE_OVERRIDE: return "FAILSAFE_OVERRIDE";
        default:                    return "UNKNOWN";
    }
}

const char *aeb_reason_name(aeb_reason_code_t r) {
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

const char *aeb_fault_name(uint32_t f) {
    switch (f) {
        case FAULT_CLEAR:                 return "NONE";
        case FAULT_CPU_STRESS:            return "CPU_STRESS";
        case FAULT_SLOW_PERCEPTION:       return "SLOW_PERCEPTION";
        case FAULT_BITFLIP_HALLUCINATION: return "BITFLIP_HALLUCINATION";
        case FAULT_SIGKILL_AI:            return "SIGKILL_AI";
        default:                          return "UNKNOWN";
    }
}

void aeb_safety_init(aeb_safety_state_t *s, uint64_t cps, bool latching_mode) {
    if (!s) return;
    memset(s, 0, sizeof(*s));
    s->cps = (cps > 0u) ? cps : 1000000000ULL;
    s->latching_mode = latching_mode;
    s->scenario_id = SCENARIO_HIGHWAY_CUTIN;
    s->d_m = 65.0f;
    s->v_ego = 25.0f;
    s->v_lead = 25.0f;
    s->mu_road = 0.85f;
    s->eta_pad = 1.0f;
    s->mass_ratio = 1.0f;
    s->min_h_cbf = 999.0f;
    s->fsm_state = FSM_FAILSAFE_OVERRIDE;
    s->last_reason = REASON_AOI_BREACH;
}

void aeb_safety_reset_metrics(aeb_safety_state_t *s) {
    if (!s) return;
    s->ai_nominal_ticks = 0;
    s->blend_ticks = 0;
    s->failsafe_ticks = 0;
    s->min_h_cbf = 999.0f;
    s->max_jerk_mps3 = 0.0f;
    s->prev_a_applied = 0.0f;
    s->collision_count = 0;
    s->transient_ticks = 0;
    s->healthy_streak = 0;
    s->ramp_ticks = 0;
    if (s->ai_seen) {
        s->fsm_state = FSM_AI_NOMINAL;
        s->last_reason = REASON_NONE;
    } else {
        s->fsm_state = FSM_FAILSAFE_OVERRIDE;
        s->last_reason = REASON_AOI_BREACH;
    }
}

uint32_t aeb_compute_ai_report_crc(const aeb_ai_report_msg_t *msg) {
    if (!msg) return 0u;
    return aeb_checksum32(msg, (uint32_t)offsetof(aeb_ai_report_msg_t, crc32));
}

bool aeb_verify_ai_report_crc(const aeb_ai_report_msg_t *msg) {
    if (!msg || msg->magic != AEB_PROTO_MAGIC) return false;
    return msg->crc32 == aeb_compute_ai_report_crc(msg);
}

bool aeb_safety_ingest_ai(aeb_safety_state_t *s, const aeb_ai_report_msg_t *msg,
                          uint64_t now_cyc, double *out_ipc_us) {
    if (!s || !msg || msg->magic != AEB_PROTO_MAGIC) return false;

    uint32_t expected_crc = aeb_compute_ai_report_crc(msg);
    s->ai_seen = true;
    s->ai_pid = msg->ai_pid;
    s->ai_seq = msg->seq;
    s->ai_rx_cyc = (msg->timestamp_cyc > 0u && msg->timestamp_cyc <= now_cyc)
                       ? msg->timestamp_cyc
                       : now_cyc;
    s->ai_risk = msg->risk_score;
    s->ai_accel = msg->accel_cmd;
    s->ai_ood = msg->ood_zscore;
    s->ai_crc_bad = (msg->crc32 != expected_crc);

    if (out_ipc_us) {
        if (s->cps > 0u && msg->timestamp_cyc > 0u && now_cyc >= msg->timestamp_cyc) {
            *out_ipc_us = ((double)(now_cyc - msg->timestamp_cyc) * 1e6) / (double)s->cps;
        } else {
            *out_ipc_us = -1.0;
        }
    }
    return true;
}

bool aeb_safety_ingest_sim(aeb_safety_state_t *s, const aeb_sim_state_msg_t *msg) {
    if (!s || !msg || msg->magic != AEB_PROTO_MAGIC) return false;

    if (s->awaiting_sim_reset) {
        if (msg->tick == 0u && msg->scenario_id == s->requested_scenario) {
            s->awaiting_sim_reset = false;
            s->scenario_id = msg->scenario_id;
            s->d_m = msg->distance_m;
            s->v_ego = msg->ego_speed_mps;
            s->v_lead = msg->lead_speed_mps;
            s->mu_road = msg->mu_road;
            s->eta_pad = msg->eta_pad;
            s->mass_ratio = (isfinite(msg->mass_ratio) && msg->mass_ratio > 0.5f)
                                ? msg->mass_ratio
                                : 1.0f;
            s->prev_sim_tick = 0u;
            s->prev_sim_v_lead = isfinite(msg->lead_speed_mps) ? msg->lead_speed_mps : 0.0f;
            s->a_lead_est = 0.0f;
            aeb_safety_reset_metrics(s);
        }
        /* Else ignore stale tick from previous scenario until vehicle_sim acknowledges reset */
        return true;
    }

    if (msg->tick == 0u || msg->tick < s->prev_sim_tick) {
        s->a_lead_est = 0.0f;
        s->prev_sim_v_lead = isfinite(msg->lead_speed_mps) ? msg->lead_speed_mps : 0.0f;
    } else if (msg->tick > s->prev_sim_tick && isfinite(msg->lead_speed_mps)) {
        float dt_s = (float)(msg->tick - s->prev_sim_tick) * 0.010f;
        if (dt_s > 0.0f) {
            float a_inst = (msg->lead_speed_mps - s->prev_sim_v_lead) / dt_s;
            s->a_lead_est = isfinite(a_inst) ? aeb_clampf(a_inst, -9.8f, 0.0f) : 0.0f;
        }
        s->prev_sim_v_lead = msg->lead_speed_mps;
    }
    s->prev_sim_tick = msg->tick;
    s->scenario_id = msg->scenario_id;
    s->d_m = msg->distance_m;
    s->v_ego = msg->ego_speed_mps;
    s->v_lead = msg->lead_speed_mps;
    s->mu_road = msg->mu_road;
    s->eta_pad = msg->eta_pad;
    s->mass_ratio = (isfinite(msg->mass_ratio) && msg->mass_ratio > 0.5f)
                        ? msg->mass_ratio
                        : 1.0f;
    if (msg->collision_flag) s->collision_count++;
    return true;
}

aeb_step_result_t aeb_safety_step(aeb_safety_state_t *s, uint64_t now_cyc) {
    aeb_step_result_t res;
    memset(&res, 0, sizeof(res));
    if (!s) return res;

    s->tick_count++;

    /* 1. Sanitize physical vehicle kinematics & detect non-finite sensor corruption */
    bool sensor_bad = (!isfinite(s->d_m)) || (!isfinite(s->v_ego)) || (!isfinite(s->v_lead));
    float d_m_safe = sensor_bad ? 0.0f : s->d_m;
    float v_ego_eff = (!sensor_bad && s->v_ego > 0.0f) ? s->v_ego : 0.0f;
    float v_lead_eff = (!sensor_bad && s->v_lead > 0.0f) ? s->v_lead : 0.0f;

    /* 2. Dynamic road adhesion & brake-pad wear effective max deceleration */
    float mu_raw = (s->override_mu > 0.0f && isfinite(s->override_mu)) ? s->override_mu : s->mu_road;
    float eta_raw = (s->override_eta > 0.0f && isfinite(s->override_eta)) ? s->override_eta : s->eta_pad;
    float mr_raw = s->mass_ratio;
    float mu = isfinite(mu_raw) ? aeb_clampf(mu_raw, 0.15f, 1.0f) : 0.15f;
    float eta = isfinite(eta_raw) ? aeb_clampf(eta_raw, 0.30f, 1.0f) : 0.30f;
    float mr = isfinite(mr_raw) ? aeb_clampf(mr_raw, 0.50f, 1.20f) : 0.50f;
    float a_max = aeb_clampf(mu * eta * mr * AEB_GRAVITY_MPS2, 1.5f, 9.8f);
    s->a_max_eff = a_max;

    /* 3. Velocity-adaptive Age-of-Information (AoI) budget (Xu et al. 2025) */
    float v_eff = (v_ego_eff > 1.0f) ? v_ego_eff : 1.0f;
    float aoi_budget = aeb_clampf((0.60f / v_eff) * 1000.0f, 15.0f, 60.0f);
    s->aoi_budget_ms = aoi_budget;

    if (s->ai_seen && s->cps > 0u && now_cyc >= s->ai_rx_cyc) {
        s->aoi_ms = (float)(((double)(now_cyc - s->ai_rx_cyc) * 1e3) / (double)s->cps);
    } else {
        s->aoi_ms = 999.0f;
    }

    /* 4. Closed-form Asymmetric Delay-Aware 1D Control Barrier Function (RSS + Molnar et al. 2022)
     * Ego is physically bounded by degraded road adhesion & brake-pad wear (a_max = mu * eta * g),
     * whereas a healthy lead vehicle on the same road can decelerate up to a_lead_max (~1.15 * mu * g).
     */
    float a_lead_max = aeb_clampf(mu * 1.15f * AEB_GRAVITY_MPS2, a_max, 9.8f);
    float tau_eff = AEB_ACTUATOR_DELAY_S + aeb_clampf(s->aoi_ms * 1e-3f, 0.0f, 0.25f);
    float d_ego_stop = (v_ego_eff * tau_eff) + ((v_ego_eff * v_ego_eff) / (2.0f * a_max));
    float d_lead_stop = (v_lead_eff * v_lead_eff) / (2.0f * a_lead_max);
    float d_stop = d_ego_stop - d_lead_stop;
    if (d_stop < 0.0f) d_stop = 0.0f;
    float h = sensor_bad ? (-AEB_D_MIN_SAFE_M) : (d_m_safe - AEB_D_MIN_SAFE_M - d_stop);
    s->h_cbf = h;
    if (!s->awaiting_sim_reset && h < s->min_h_cbf) s->min_h_cbf = h;

    float a_safe = 0.0f;
    if (h <= AEB_H_CRIT_M) {
        a_safe = -a_max;
    } else if (h < AEB_H_WARN_M) {
        /* Exact CBF-QP constraint: dh/dt + gamma*h >= 0, accounting for lead braking */
        float a_lead_est = isfinite(s->a_lead_est) ? aeb_clampf(s->a_lead_est, -9.8f, 0.0f) : 0.0f;
        float lead_term = (a_lead_max > 0.1f) ? ((v_lead_eff / a_lead_max) * a_lead_est) : 0.0f;
        float num = (v_lead_eff - v_ego_eff) + lead_term + AEB_CBF_GAMMA * h;
        float denom = tau_eff + (v_ego_eff / a_max);
        if (denom < 0.15f) denom = 0.15f;
        float req = num / denom;
        a_safe = aeb_clampf(req, -a_max, 0.0f);
    }
    s->a_safe = a_safe;

    /* 5. Physics-consistency, bit-flip, CRC & OOD verification in TCB */
    bool numeric_bad = (!isfinite(s->ai_accel)) || (!isfinite(s->ai_risk)) ||
                       (!isfinite(s->ai_ood)) || (s->ai_ood < 0.0f) ||
                       (s->ai_accel < -10.5f) || (s->ai_accel > 4.5f) ||
                       (s->ai_risk < 0.0f) || (s->ai_risk > 1.0f);

    float v_rel = v_ego_eff - v_lead_eff;
    float ttc_kin = (v_rel > 0.2f) ? (d_m_safe / v_rel) : 99.0f;
    bool hallucination = (!sensor_bad) && s->ai_seen && (
        (h < AEB_H_WARN_M && s->ai_risk < 0.20f && s->ai_accel > -0.5f) ||
        (ttc_kin < 2.5f && s->ai_risk < 0.20f && s->ai_accel > -1.0f)
    );
    bool aoi_breach = (!s->ai_seen) || (s->aoi_ms > aoi_budget);
    bool ood_high = s->ai_seen && (s->ai_ood > AEB_OOD_Z_THRESH);

    /* 6. 3-State Synergistic Simplex FSM (or Classical Latching Simplex when latching_mode=true) */
    aeb_fsm_state_t prev = s->fsm_state;
    aeb_fsm_state_t next = prev;
    aeb_reason_code_t reason = REASON_NONE;

    if (s->ai_crc_bad) {
        next = FSM_FAILSAFE_OVERRIDE;
        reason = REASON_CRC_ERROR;
        s->healthy_streak = 0;
        s->ramp_ticks = 0;
    } else if (numeric_bad) {
        next = FSM_FAILSAFE_OVERRIDE;
        reason = REASON_BITFLIP_NUMERIC;
        s->healthy_streak = 0;
        s->ramp_ticks = 0;
    } else if (hallucination) {
        next = FSM_FAILSAFE_OVERRIDE;
        reason = REASON_HALLUCINATION;
        s->healthy_streak = 0;
        s->ramp_ticks = 0;
    } else if (h <= AEB_H_CRIT_M) {
        next = FSM_FAILSAFE_OVERRIDE;
        reason = REASON_CBF_CRITICAL;
        s->healthy_streak = 0;
        s->ramp_ticks = 0;
    } else if (aoi_breach || ood_high) {
        s->healthy_streak = 0;
        s->transient_ticks++;
        if (s->latching_mode || prev == FSM_FAILSAFE_OVERRIDE ||
            s->transient_ticks > AEB_RECOVERY_DEADLINE_TICKS) {
            next = FSM_FAILSAFE_OVERRIDE;
            reason = aoi_breach ? REASON_AOI_BREACH : REASON_OOD_HIGH;
            s->ramp_ticks = 0;
        } else {
            next = FSM_GUARDED_BLEND;
            reason = aoi_breach ? REASON_AOI_BREACH : REASON_OOD_HIGH;
        }
    } else {
        s->transient_ticks = 0;
        s->healthy_streak++;

        if (prev == FSM_FAILSAFE_OVERRIDE) {
            if (!s->latching_mode && h > AEB_H_REENTER_M &&
                s->healthy_streak >= AEB_REENTER_HEALTHY_TICKS) {
                next = FSM_GUARDED_BLEND;
                s->ramp_ticks = 1;
                reason = REASON_RECOVERY_COMPLETE;
            }
        } else if (prev == FSM_GUARDED_BLEND) {
            if (h <= AEB_H_WARN_M) {
                next = FSM_GUARDED_BLEND;
                s->ramp_ticks = 0;
                reason = REASON_CBF_WARN;
            } else if (!s->latching_mode && h > AEB_H_REENTER_M &&
                       s->healthy_streak >= AEB_REENTER_HEALTHY_TICKS) {
                s->ramp_ticks++;
                if (s->ramp_ticks >= AEB_BLEND_RAMP_TICKS) {
                    next = FSM_AI_NOMINAL;
                    s->ramp_ticks = 0;
                    reason = REASON_RECOVERY_COMPLETE;
                }
            }
        } else {
            if (h <= AEB_H_WARN_M) {
                next = s->latching_mode ? FSM_FAILSAFE_OVERRIDE : FSM_GUARDED_BLEND;
                s->ramp_ticks = 0;
                reason = REASON_CBF_WARN;
            }
        }
    }

    s->fsm_state = next;
    if (next != prev) {
        s->last_reason = reason;
        res.transitioned = true;
    }

    /* 7. Applied longitudinal acceleration & jerk tracking */
    float applied;
    if (next == FSM_AI_NOMINAL) {
        s->blend_alpha = 1.0f;
        applied = aeb_clampf(s->ai_accel, -a_max, 2.0f);
        s->ai_nominal_ticks++;
    } else if (next == FSM_GUARDED_BLEND) {
        float alpha_h = aeb_clampf((h - AEB_H_CRIT_M) / (AEB_H_WARN_M - AEB_H_CRIT_M), 0.0f, 1.0f);
        float alpha_r = (s->ramp_ticks > 0u)
                            ? aeb_clampf((float)s->ramp_ticks / (float)AEB_BLEND_RAMP_TICKS, 0.0f, 1.0f)
                            : alpha_h;
        float alpha = (alpha_h < alpha_r) ? alpha_h : alpha_r;
        if (aoi_breach || ood_high) alpha *= 0.25f;
        s->blend_alpha = alpha;
        applied = alpha * aeb_clampf(s->ai_accel, -a_max, 2.0f) + (1.0f - alpha) * a_safe;
        s->blend_ticks++;
    } else {
        s->blend_alpha = 0.0f;
        applied = a_safe;
        s->failsafe_ticks++;
    }

    float jerk = fabsf(applied - s->prev_a_applied) / 0.010f;
    if (s->tick_count > 5u && jerk > s->max_jerk_mps3) s->max_jerk_mps3 = jerk;
    s->prev_a_applied = applied;
    s->a_applied = applied;

    res.prev_state = prev;
    res.new_state = next;
    res.reason = reason;
    res.h_cbf = h;
    res.a_safe = a_safe;
    res.a_applied = applied;
    res.blend_alpha = s->blend_alpha;
    res.aoi_ms = s->aoi_ms;
    res.aoi_budget_ms = s->aoi_budget_ms;
    return res;
}
