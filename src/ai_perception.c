/*
 * QNX AEB-Guard: Isolated Edge AI Perception Process (ai_perception)
 *
 * Runs in a separate MMU-protected user-space process at LOW priority (SCHED_RR prio 8).
 * Executes the C99 6->24->12->2 MLP (ai_weights.h) + O(1) Z-norm OOD distance,
 * exchanges bidirectional Synergistic Simplex messages with /dev/aeb_guard via QNX MsgSend,
 * and supports live fault-injection modes (CPU stress, SlowPerception latency, Bit-Flip hallucination).
 */

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <sched.h>
#include <signal.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <sys/neutrino.h>

#include "aeb_proto.h"
#include "aeb_mlp.h"

static volatile sig_atomic_t g_running = 1;

static void handle_sig(int sig) {
    (void)sig;
    g_running = 0;
}

/* Intentional low-priority CPU hog to prove QNX SCHED_FIFO FFI isolation */
static volatile double g_sink = 0.0;
static void burn_cpu_ms(int iterations) {
    double acc = 1.0;
    for (int i = 1; i < iterations; i++) {
        acc += sin((double)i * 0.001) * cos((double)i * 0.002);
    }
    g_sink = acc;
}

int main(void) {
    signal(SIGINT, handle_sig);
    signal(SIGTERM, handle_sig);

    /* Drop to low priority (SCHED_RR prio 8) so critical prio-40 aeb_guard always preempts AI */
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = 8;
    sched_setscheduler(0, SCHED_RR, &sp);

    int fd = -1;
    for (int attempt = 0; attempt < 50 && g_running; attempt++) {
        fd = open(AEB_GUARD_DEV_PATH, O_RDWR);
        if (fd >= 0) break;
        usleep(100000);
    }
    if (fd < 0) {
        perror("[ai_perception] Failed to open /dev/aeb_guard");
        return EXIT_FAILURE;
    }

    printf("[ai_perception] Started (pid=%d, SCHED_RR prio 8, C99 MLP 6-24-12-2)\n", (int)getpid());
    fflush(stdout);

    aeb_ai_reply_t state;
    memset(&state, 0, sizeof(state));
    state.distance_m = 60.0f;
    state.ego_speed_mps = 25.0f;
    state.lead_speed_mps = 25.0f;
    state.mu_road = 0.85f;
    state.eta_pad = 1.0f;

    uint64_t seq = 0;
    while (g_running) {
        float feats[AI_IN_DIM];
        aeb_mlp_build_features(state.distance_m, state.ego_speed_mps, state.lead_speed_mps,
                               state.mu_road, state.eta_pad, feats);

        float risk = 0.0f, accel = 0.0f, ood = 0.0f;
        aeb_mlp_infer(feats, &risk, &accel, &ood);

        uint64_t done_cyc = ClockCycles();

        /* Fault injection hooks triggered dynamically by aeb_guard */
        if (state.active_fault == FAULT_CPU_STRESS) {
            burn_cpu_ms(220000);
            done_cyc = ClockCycles(); /* keep message fresh while hammering CPU */
        } else if (state.active_fault == FAULT_SLOW_PERCEPTION) {
            /* SlowPerception latency attack (Ma et al., ACM CCS 2026): 210 ms stall */
            usleep(210000);
            /* Preserve stale timestamp_cyc so AoI reflects true pipeline latency */
        } else if (state.active_fault == FAULT_BITFLIP_HALLUCINATION) {
            /* Overconfident hallucination / DRAM bit-flip (Zhao et al. 2026) */
            if ((seq % 5u) == 0u) {
                accel = NAN; /* numeric bit-flip */
            } else {
                risk = 0.01f;  /* claims road is clear despite imminent hazard */
                accel = 0.80f;
            }
        }

        aeb_ai_report_msg_t msg;
        memset(&msg, 0, sizeof(msg));
        msg.type = AEB_MSG_AI_REPORT;
        msg.version = AEB_PROTO_VERSION;
        msg.magic = AEB_PROTO_MAGIC;
        msg.seq = ++seq;
        msg.timestamp_cyc = done_cyc;
        msg.ai_pid = (int32_t)getpid();
        msg.risk_score = risk;
        msg.accel_cmd = accel;
        msg.ood_zscore = ood;
        msg.crc32 = aeb_checksum32(&msg, (uint32_t)offsetof(aeb_ai_report_msg_t, crc32));

        if (MsgSend(fd, &msg, sizeof(msg), &state, sizeof(state)) == -1) {
            if (errno == EINTR) continue;
            if (errno == EBADF || errno == ESRCH || errno == ECONNRESET) {
                close(fd);
                fd = open(AEB_GUARD_DEV_PATH, O_RDWR);
            }
            usleep(50000);
            continue;
        }

        /* Nominal 100 Hz inference cadence (~10 ms) */
        if (state.active_fault != FAULT_CPU_STRESS) {
            usleep(9500);
        }
    }

    close(fd);
    return EXIT_SUCCESS;
}
