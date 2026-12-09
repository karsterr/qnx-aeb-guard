#ifndef AEB_PROTO_H
#define AEB_PROTO_H

#include <stdint.h>

#define AEB_GUARD_DEV_PATH "/dev/aeb_guard"
#define AEB_ISMR_DEV_PATH  "/dev/aeb_guard_ismr"
#define AEB_PROTO_MAGIC    0x41454238u /* "AEB8" */
#define AEB_PROTO_VERSION  2u

#define AEB_TELEM_TCP_PORT 9000
#define AEB_CTRL_TCP_PORT  9001

/* Custom QNX MsgSend message types (above _IO_MAX = 0x1ff) */
#define AEB_MSG_AI_REPORT   0x401u
#define AEB_MSG_SIM_STATE   0x402u
#define AEB_MSG_FAULT_CMD   0x403u
#define AEB_MSG_SUPERVISOR  0x404u

typedef enum {
    FSM_AI_NOMINAL = 0,
    FSM_GUARDED_BLEND = 1,
    FSM_FAILSAFE_OVERRIDE = 2
} aeb_fsm_state_t;

typedef enum {
    REASON_NONE = 0,
    REASON_CBF_WARN = 1,
    REASON_CBF_CRITICAL = 2,
    REASON_AOI_BREACH = 3,
    REASON_BITFLIP_NUMERIC = 4,
    REASON_HALLUCINATION = 5,
    REASON_OOD_HIGH = 6,
    REASON_AI_DEAD = 7,
    REASON_RECOVERY_COMPLETE = 8,
    REASON_CRC_ERROR = 9
} aeb_reason_code_t;

typedef enum {
    FAULT_CLEAR = 0,
    FAULT_CPU_STRESS = 1,
    FAULT_SLOW_PERCEPTION = 2,
    FAULT_BITFLIP_HALLUCINATION = 3,
    FAULT_SIGKILL_AI = 4
} aeb_fault_type_t;

typedef enum {
    SCENARIO_HIGHWAY_CUTIN = 1,
    SCENARIO_WET_WORN_PADS = 2,
    SCENARIO_URBAN_PEDESTRIAN = 3
} aeb_scenario_t;

/* Message sent from ai_perception -> aeb_guard via QNX MsgSend */
typedef struct {
    uint16_t type;          /* AEB_MSG_AI_REPORT */
    uint16_t version;       /* AEB_PROTO_VERSION */
    uint32_t magic;         /* AEB_PROTO_MAGIC */
    uint64_t seq;
    uint64_t timestamp_cyc; /* ClockCycles() at inference completion */
    int32_t  ai_pid;
    float    risk_score;    /* [0, 1] */
    float    accel_cmd;     /* proposed longitudinal accel [m/s^2], negative = brake */
    float    ood_zscore;    /* constant-time normalized OOD distance */
    uint32_t crc32;         /* payload integrity checksum */
} aeb_ai_report_msg_t;

/* Synergistic reply from aeb_guard -> ai_perception (carries latest sensor state + fault control) */
typedef struct {
    uint32_t magic;
    uint32_t fsm_state;
    uint32_t active_fault;  /* aeb_fault_type_t for fault injection */
    uint32_t scenario_id;
    float    distance_m;
    float    ego_speed_mps;
    float    lead_speed_mps;
    float    mu_road;
    float    eta_pad;
    float    h_cbf_m;       /* safety feedback to ML layer (Synergistic Simplex) */
    uint64_t guard_tick;
} aeb_ai_reply_t;

/* Message sent from vehicle_sim -> aeb_guard via QNX MsgSend */
typedef struct {
    uint16_t type;          /* AEB_MSG_SIM_STATE */
    uint16_t version;
    uint32_t magic;
    uint64_t tick;
    uint32_t scenario_id;
    uint32_t collision_flag;
    float    distance_m;    /* headway distance to obstacle [m] */
    float    ego_speed_mps; /* ego speed [m/s] */
    float    lead_speed_mps;/* lead obstacle speed [m/s] */
    float    mu_road;       /* road adhesion coefficient [0.2 .. 0.9] */
    float    eta_pad;       /* brake pad efficiency [0.4 .. 1.0] */
    float    mass_ratio;    /* m_nom / m_eff [0.7 .. 1.1] */
} aeb_sim_state_msg_t;

/* Reply from aeb_guard -> vehicle_sim */
typedef struct {
    uint32_t magic;
    uint32_t fsm_state;
    uint32_t reason_code;
    uint32_t requested_scenario; /* non-zero triggers scenario reset */
    uint32_t scenario_seq;       /* increments on each reset request */
    float    applied_accel_mps2;
    float    h_cbf_m;
    float    blend_alpha;
    float    override_mu;        /* > 0 overrides road mu */
    float    override_eta;       /* > 0 overrides brake pad efficiency */
    uint64_t guard_tick;
} aeb_sim_reply_t;

/* Supervisor notification (AI crash / restart timing) */
typedef struct {
    uint16_t type;          /* AEB_MSG_SUPERVISOR */
    uint16_t version;
    uint32_t magic;
    int32_t  old_pid;
    int32_t  new_pid;
    uint32_t restart_count;
    float    recovery_ms;
} aeb_supervisor_msg_t;

/* Simple deterministic FNV-1a/CRC-style 32-bit checksum for IPC payload integrity */
static inline uint32_t aeb_checksum32(const void *data, uint32_t len) {
    if (data == (const void *)0) {
        return 0u;
    }
    const uint8_t *p = (const uint8_t *)data;
    uint32_t h = 2166136261u;
    for (uint32_t i = 0; i < len; i++) {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
}

#endif /* AEB_PROTO_H */
