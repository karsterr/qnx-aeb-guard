#ifndef AEB_PROTO_H
#define AEB_PROTO_H

#include <stdint.h>

#define AEB_GUARD_DEV_PATH "/dev/aeb_guard"
#define AEB_PROTO_MAGIC    0x41454238u /* "AEB8" */
#define AEB_PROTO_VERSION  1u

/* Custom QNX MsgSend message types (above _IO_MAX) */
#define AEB_MSG_AI_REPORT   0x401u
#define AEB_MSG_SIM_STATE   0x402u
#define AEB_MSG_FAULT_CMD   0x403u
#define AEB_MSG_GET_STATUS  0x404u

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
    REASON_RECOVERY_COMPLETE = 8
} aeb_reason_code_t;

typedef enum {
    FAULT_CLEAR = 0,
    FAULT_CPU_STRESS = 1,
    FAULT_SLOW_PERCEPTION = 2,
    FAULT_BITFLIP_HALLUCINATION = 3,
    FAULT_SIGKILL_AI = 4
} aeb_fault_type_t;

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
    float    ood_zscore;    /* constant-time Mahalanobis/Z-norm OOD distance */
    uint32_t crc32;         /* simple integrity check */
} aeb_ai_report_msg_t;

/* Message sent from vehicle_sim -> aeb_guard via QNX MsgSend */
typedef struct {
    uint16_t type;          /* AEB_MSG_SIM_STATE */
    uint16_t version;
    uint32_t magic;
    uint64_t tick;
    float    distance_m;    /* headway distance to obstacle [m] */
    float    ego_speed_mps; /* ego speed [m/s] */
    float    lead_speed_mps;/* lead obstacle speed [m/s] */
    float    mu_road;       /* road adhesion coefficient [0.2 .. 0.9] */
    float    eta_pad;       /* brake pad efficiency [0.4 .. 1.0] */
    float    mass_ratio;    /* m_nom / m_eff [0.7 .. 1.1] */
} aeb_sim_state_msg_t;

/* Reply from aeb_guard -> vehicle_sim / ai_perception */
typedef struct {
    uint32_t magic;
    uint32_t fsm_state;
    uint32_t reason_code;
    float    applied_accel_mps2;
    float    h_cbf_m;
    float    blend_alpha;
    uint64_t guard_tick;
} aeb_guard_reply_t;

/* Fault / scenario command message */
typedef struct {
    uint16_t type;          /* AEB_MSG_FAULT_CMD */
    uint16_t version;
    uint32_t magic;
    uint32_t fault_type;    /* aeb_fault_type_t */
    float    param1;        /* e.g. mu_road or latency ms */
    float    param2;        /* e.g. eta_pad */
} aeb_fault_cmd_msg_t;

#endif /* AEB_PROTO_H */
