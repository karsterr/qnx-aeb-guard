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
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#include <sys/iofunc.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/resmgr.h>
#include <sys/slog2.h>
#include <sys/syspage.h>

#include "aeb_proto.h"
#include "aeb_safety_core.h"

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

    /* Shared OS-independent C99 safety core state */
    aeb_safety_state_t safety;

    /* Real-time jitter & IPC telemetry */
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

static void record_ismr_event(guard_ctx_t *c, aeb_fsm_state_t prev, aeb_fsm_state_t next, aeb_reason_code_t reason) {
    ismr_event_t *ev = &c->events[c->event_head];
    ev->tick = c->safety.tick_count;
    ev->cyc = ClockCycles();
    ev->prev_state = prev;
    ev->new_state = next;
    ev->reason = reason;
    ev->d_m = c->safety.d_m;
    ev->v_mps = c->safety.v_ego;
    ev->h_cbf = c->safety.h_cbf;
    ev->aoi_ms = c->safety.aoi_ms;
    ev->jitter_us = (float)c->last_jitter_us;
    ev->ai_pid = c->safety.ai_pid;

    c->event_head = (c->event_head + 1u) % ISMR_RING_CAP;
    if (c->event_count < ISMR_RING_CAP) c->event_count++;

    if (c->slog_buf != NULL) {
        slog2f(c->slog_buf, 100, SLOG2_NOTICE,
               "ISMR tick=%llu %s->%s reason=%s d=%.2f v=%.2f h=%.2f aoi=%.1fms jitter=%.1fus pid=%d",
               (unsigned long long)ev->tick, aeb_fsm_name(prev), aeb_fsm_name(next),
               aeb_reason_name(reason), ev->d_m, ev->v_mps, ev->h_cbf,
               ev->aoi_ms, ev->jitter_us, ev->ai_pid);
    }
}

/* Closed-form 1D delay-aware CBF + Synergistic Simplex FSM step (O(1), <2 us) */
static void safety_step_locked(guard_ctx_t *c, uint64_t now_cyc) {
    /* 1. Measure real ClockCycles() 100 Hz loop jitter */
    if (c->last_tick_cyc != 0 && now_cyc >= c->last_tick_cyc && c->safety.cps > 0u) {
        double dt_us = ((double)(now_cyc - c->last_tick_cyc) * 1e6) / (double)c->safety.cps;
        double jitter = fabs(dt_us - AEB_LOOP_PERIOD_US);
        c->last_jitter_us = jitter;
        if (jitter > c->max_jitter_us) c->max_jitter_us = jitter;
        c->jitter_ring[c->jitter_ring_idx] = jitter;
        c->jitter_ring_idx = (c->jitter_ring_idx + 1u) % JITTER_HIST_CAP;
        if (c->jitter_ring_len < JITTER_HIST_CAP) c->jitter_ring_len++;
    }
    c->last_tick_cyc = now_cyc;

    /* 2. Execute pure C99 deterministic safety step */
    aeb_step_result_t res = aeb_safety_step(&c->safety, now_cyc);
    if (res.transitioned) {
        record_ismr_event(c, res.prev_state, res.new_state, res.reason);
    }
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
        ConnectDetach(coid);
        ChannelDestroy(chid);
        return NULL;
    }

    struct itimerspec its;
    its.it_value.tv_sec = 0;
    its.it_value.tv_nsec = AEB_LOOP_PERIOD_NS;
    its.it_interval.tv_sec = 0;
    its.it_interval.tv_nsec = AEB_LOOP_PERIOD_NS;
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
    if (!buf || cap == 0) return -1;
    pthread_mutex_lock(&g_ctx.lock);
    const aeb_safety_state_t *s = &g_ctx.safety;
    double p50, p95, p99;
    compute_jitter_percentiles(&g_ctx, &p50, &p95, &p99);
    uint64_t denom = s->ai_nominal_ticks + s->blend_ticks + s->failsafe_ticks;
    double util = (denom > 0) ? (100.0 * (double)s->ai_nominal_ticks / (double)denom) : 0.0;
    float mu = (s->override_mu > 0.0f) ? s->override_mu : s->mu_road;
    float eta = (s->override_eta > 0.0f) ? s->override_eta : s->eta_pad;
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
        (unsigned long long)s->tick_count,
        s->latching_mode ? "LATCHING" : "SYNERGISTIC",
        s->scenario_id,
        aeb_fsm_name(s->fsm_state), aeb_reason_name(s->last_reason),
        aeb_fault_name(s->active_fault),
        aeb_safe_json_f(s->d_m, 0.0f), aeb_safe_json_f(s->v_ego, 0.0f), aeb_safe_json_f(s->v_lead, 0.0f),
        aeb_safe_json_f(mu, 0.85f), aeb_safe_json_f(eta, 1.0f), aeb_safe_json_f(s->a_max_eff, 0.0f),
        aeb_safe_json_f(s->h_cbf, 0.0f), aeb_safe_json_f(s->min_h_cbf, 0.0f),
        aeb_safe_json_f(s->a_safe, 0.0f), aeb_safe_json_f(s->a_applied, 0.0f), aeb_safe_json_f(s->blend_alpha, 0.0f),
        s->ai_pid, aeb_safe_json_f(s->ai_risk, -1.0f), aeb_safe_json_f(s->ai_accel, -999.0f), aeb_safe_json_f(s->ai_ood, -1.0f),
        s->ai_restarts, aeb_safe_json_f(s->last_recovery_ms, 0.0f),
        aeb_safe_json_f(s->aoi_ms, 0.0f), aeb_safe_json_f(s->aoi_budget_ms, 0.0f),
        isfinite(g_ctx.last_ipc_us) ? g_ctx.last_ipc_us : 0.0,
        isfinite(g_ctx.max_ipc_us) ? g_ctx.max_ipc_us : 0.0,
        isfinite(g_ctx.last_jitter_us) ? g_ctx.last_jitter_us : 0.0,
        isfinite(p50) ? p50 : 0.0, isfinite(p95) ? p95 : 0.0, isfinite(p99) ? p99 : 0.0,
        isfinite(g_ctx.max_jitter_us) ? g_ctx.max_jitter_us : 0.0,
        isfinite(util) ? util : 0.0, aeb_safe_json_f(s->max_jerk_mps3, 0.0f), s->collision_count,
        g_ctx.event_count);
    pthread_mutex_unlock(&g_ctx.lock);
    if (len < 0) return -1;
    if ((size_t)len >= cap) return (int)(cap - 1);
    return len;
}

static int format_ismr_jsonl(char *buf, size_t cap) {
    if (!buf || cap == 0) return 0;
    pthread_mutex_lock(&g_ctx.lock);
    size_t off = 0;
    uint32_t start = (g_ctx.event_count < ISMR_RING_CAP) ? 0u : g_ctx.event_head;
    for (uint32_t i = 0; i < g_ctx.event_count && off + 256 < cap; i++) {
        const ismr_event_t *ev = &g_ctx.events[(start + i) % ISMR_RING_CAP];
        int n = snprintf(buf + off, cap - off,
            "{\"tick\":%llu,\"prev\":\"%s\",\"next\":\"%s\",\"reason\":\"%s\","
            "\"d_m\":%.2f,\"v_mps\":%.2f,\"h_cbf\":%.2f,\"aoi_ms\":%.2f,\"jitter_us\":%.2f,\"ai_pid\":%d}\n",
            (unsigned long long)ev->tick, aeb_fsm_name(ev->prev_state), aeb_fsm_name(ev->new_state),
            aeb_reason_name(ev->reason), aeb_safe_json_f(ev->d_m, 0.0f), aeb_safe_json_f(ev->v_mps, 0.0f),
            aeb_safe_json_f(ev->h_cbf, 0.0f), aeb_safe_json_f(ev->aoi_ms, 0.0f),
            aeb_safe_json_f(ev->jitter_us, 0.0f), ev->ai_pid);
        if (n <= 0 || (size_t)n >= cap - off) break;
        off += (size_t)n;
    }
    pthread_mutex_unlock(&g_ctx.lock);
    return (int)off;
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
    if (ctp->info.msglen < (int)sizeof(mtype)) {
        MsgError(ctp->rcvid, EINVAL);
        return 0;
    }
    memcpy(&mtype, ctp->msg, sizeof(mtype));
    uint64_t now = ClockCycles();

    if (mtype == AEB_MSG_AI_REPORT && ctp->info.msglen >= (int)sizeof(aeb_ai_report_msg_t)) {
        aeb_ai_report_msg_t m;
        memcpy(&m, ctp->msg, sizeof(m));
        if (m.magic != AEB_PROTO_MAGIC) {
            MsgError(ctp->rcvid, EINVAL);
            return 0;
        }
        aeb_ai_reply_t rep;
        memset(&rep, 0, sizeof(rep));

        pthread_mutex_lock(&g_ctx.lock);
        double ipc_us = -1.0;
        aeb_safety_ingest_ai(&g_ctx.safety, &m, now, &ipc_us);
        if (ipc_us >= 0.0) {
            g_ctx.last_ipc_us = ipc_us;
            if (ipc_us < 50000.0 && ipc_us > g_ctx.max_ipc_us) g_ctx.max_ipc_us = ipc_us;
        }

        const aeb_safety_state_t *s = &g_ctx.safety;
        rep.magic = AEB_PROTO_MAGIC;
        rep.fsm_state = (uint32_t)s->fsm_state;
        rep.active_fault = s->active_fault;
        rep.scenario_id = s->scenario_id;
        rep.distance_m = s->d_m;
        rep.ego_speed_mps = s->v_ego;
        rep.lead_speed_mps = s->v_lead;
        rep.mu_road = (s->override_mu > 0.0f) ? s->override_mu : s->mu_road;
        rep.eta_pad = (s->override_eta > 0.0f) ? s->override_eta : s->eta_pad;
        rep.h_cbf_m = s->h_cbf;
        rep.guard_tick = s->tick_count;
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
        aeb_safety_ingest_sim(&g_ctx.safety, &m);

        const aeb_safety_state_t *s = &g_ctx.safety;
        rep.magic = AEB_PROTO_MAGIC;
        rep.fsm_state = (uint32_t)s->fsm_state;
        rep.reason_code = (uint32_t)s->last_reason;
        rep.requested_scenario = s->requested_scenario;
        rep.scenario_seq = s->scenario_seq;
        rep.applied_accel_mps2 = s->a_applied;
        rep.h_cbf_m = s->h_cbf;
        rep.blend_alpha = s->blend_alpha;
        rep.override_mu = s->override_mu;
        rep.override_eta = s->override_eta;
        rep.guard_tick = s->tick_count;
        pthread_mutex_unlock(&g_ctx.lock);

        MsgReply(ctp->rcvid, EOK, &rep, sizeof(rep));
        return 0;
    }

    if (mtype == AEB_MSG_SUPERVISOR && ctp->info.msglen >= (int)sizeof(aeb_supervisor_msg_t)) {
        aeb_supervisor_msg_t m;
        memcpy(&m, ctp->msg, sizeof(m));
        if (m.magic != AEB_PROTO_MAGIC) {
            MsgError(ctp->rcvid, EINVAL);
            return 0;
        }
        pthread_mutex_lock(&g_ctx.lock);
        g_ctx.safety.ai_restarts = m.restart_count;
        g_ctx.safety.last_recovery_ms = isfinite(m.recovery_ms) ? m.recovery_ms : 0.0f;
        g_ctx.safety.ai_pid = m.new_pid;
        record_ismr_event(&g_ctx, g_ctx.safety.fsm_state, g_ctx.safety.fsm_state, REASON_AI_DEAD);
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
        struct timeval rcv_tv;
        rcv_tv.tv_sec = 3;
        rcv_tv.tv_usec = 0;
        setsockopt(cli, SOL_SOCKET, SO_RCVTIMEO, &rcv_tv, sizeof(rcv_tv));

        char cmd[256];
        ssize_t n = recv(cli, cmd, sizeof(cmd) - 1, 0);
        if (n > 0) {
            cmd[n] = '\0';
            char resp[16384];
            int rlen = 0;
            if (strncmp(cmd, "FAULT CLEAR", 11) == 0) {
                pthread_mutex_lock(&g_ctx.lock);
                g_ctx.safety.active_fault = FAULT_CLEAR;
                pthread_mutex_unlock(&g_ctx.lock);
                rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"fault\":\"NONE\"}\n");
            } else if (strncmp(cmd, "FAULT CPU_STRESS", 16) == 0) {
                pthread_mutex_lock(&g_ctx.lock);
                g_ctx.safety.active_fault = FAULT_CPU_STRESS;
                pthread_mutex_unlock(&g_ctx.lock);
                rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"fault\":\"CPU_STRESS\"}\n");
            } else if (strncmp(cmd, "FAULT SLOW_PERCEPTION", 21) == 0) {
                pthread_mutex_lock(&g_ctx.lock);
                g_ctx.safety.active_fault = FAULT_SLOW_PERCEPTION;
                pthread_mutex_unlock(&g_ctx.lock);
                rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"fault\":\"SLOW_PERCEPTION\"}\n");
            } else if (strncmp(cmd, "FAULT BITFLIP", 13) == 0) {
                pthread_mutex_lock(&g_ctx.lock);
                g_ctx.safety.active_fault = FAULT_BITFLIP_HALLUCINATION;
                pthread_mutex_unlock(&g_ctx.lock);
                rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"fault\":\"BITFLIP_HALLUCINATION\"}\n");
            } else if (strncmp(cmd, "FAULT KILL_AI", 13) == 0) {
                int32_t target_pid = 0;
                pthread_mutex_lock(&g_ctx.lock);
                target_pid = g_ctx.safety.ai_pid;
                g_ctx.safety.active_fault = FAULT_CLEAR;
                g_ctx.safety.ai_seen = false;
                pthread_mutex_unlock(&g_ctx.lock);
                if (target_pid > 1) kill(target_pid, SIGKILL);
                rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"killed_pid\":%d}\n", target_pid);
            } else if (strncmp(cmd, "SCENARIO ", 9) == 0) {
                int sc_i = atoi(cmd + 9);
                uint32_t sc = (sc_i >= 1 && sc_i <= 3) ? (uint32_t)sc_i : 1u;
                pthread_mutex_lock(&g_ctx.lock);
                g_ctx.safety.requested_scenario = sc;
                g_ctx.safety.scenario_seq++;
                g_ctx.safety.awaiting_sim_reset = true;
                g_ctx.safety.override_mu = 0.0f;
                g_ctx.safety.override_eta = 0.0f;
                g_ctx.safety.active_fault = FAULT_CLEAR;
                aeb_safety_reset_metrics(&g_ctx.safety);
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
                if (sscanf(cmd + 4, "%f %f", &mu, &eta) == 2 && isfinite(mu) && isfinite(eta)) {
                    float c_mu = aeb_clampf(mu, 0.20f, 0.95f);
                    float c_eta = aeb_clampf(eta, 0.40f, 1.00f);
                    pthread_mutex_lock(&g_ctx.lock);
                    g_ctx.safety.override_mu = c_mu;
                    g_ctx.safety.override_eta = c_eta;
                    pthread_mutex_unlock(&g_ctx.lock);
                    rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"mu\":%.2f,\"eta\":%.2f}\n", c_mu, c_eta);
                } else {
                    rlen = snprintf(resp, sizeof(resp), "{\"ok\":false,\"error\":\"invalid env\"}\n");
                }
            } else if (strncmp(cmd, "MODE LATCHING", 13) == 0) {
                pthread_mutex_lock(&g_ctx.lock);
                g_ctx.safety.latching_mode = true;
                aeb_safety_reset_metrics(&g_ctx.safety);
                pthread_mutex_unlock(&g_ctx.lock);
                rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"mode\":\"LATCHING\"}\n");
            } else if (strncmp(cmd, "MODE SYNERGISTIC", 16) == 0) {
                pthread_mutex_lock(&g_ctx.lock);
                g_ctx.safety.latching_mode = false;
                aeb_safety_reset_metrics(&g_ctx.safety);
                pthread_mutex_unlock(&g_ctx.lock);
                rlen = snprintf(resp, sizeof(resp), "{\"ok\":true,\"mode\":\"SYNERGISTIC\"}\n");
            } else if (strncmp(cmd, "ISMR", 4) == 0) {
                rlen = format_ismr_jsonl(resp, sizeof(resp));
            } else {
                rlen = format_status_json(resp, sizeof(resp));
            }
            if (rlen > 0) {
                size_t send_len = ((size_t)rlen < sizeof(resp)) ? (size_t)rlen : (sizeof(resp) - 1);
                send_all(cli, resp, send_len);
            }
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

    bool latching = false;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--latching") == 0) latching = true;
    }

    memset(&g_ctx, 0, sizeof(g_ctx));
    pthread_mutex_init(&g_ctx.lock, NULL);
    uint64_t cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
    aeb_safety_init(&g_ctx.safety, cps, latching);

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
    int rt_rc = pthread_create(&rt_tid, &rt_attr, rt_control_thread, NULL);
    pthread_attr_destroy(&rt_attr);
    if (rt_rc != 0) {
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
           g_ctx.safety.latching_mode ? "LATCHING" : "SYNERGISTIC");
    fflush(stdout);

    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    if (!ctp) {
        perror("dispatch_context_alloc");
        return EXIT_FAILURE;
    }
    while (g_running) {
        if ((ctp = dispatch_block(ctp)) == NULL) {
            if (errno == EINTR) continue;
            break;
        }
        dispatch_handler(ctp);
    }

    printf("[aeb_guard] Shutdown after %llu ticks (max_jitter=%.2f us, events=%u).\n",
           (unsigned long long)g_ctx.safety.tick_count, g_ctx.max_jitter_us, g_ctx.event_count);
    return EXIT_SUCCESS;
}
