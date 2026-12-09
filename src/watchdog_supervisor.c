/*
 * QNX AEB-Guard: Watchdog Supervisor (watchdog_supervisor)
 *
 * Spawns and monitors the isolated ai_perception process.
 * On crash (SIGKILL / SIGSEGV / unexpected exit), measures real recovery latency
 * using QNX ClockCycles(), respawns ai_perception with a new PID within milliseconds,
 * and notifies /dev/aeb_guard via QNX MsgSend for ISMR black-box logging.
 */

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>
#include <sys/wait.h>
#include <unistd.h>

#include "aeb_proto.h"

extern char **environ;

static volatile sig_atomic_t g_running = 1;
static volatile sig_atomic_t g_child_pid = -1;

static void handle_sig(int sig) {
    (void)sig;
    g_running = 0;
    pid_t child = (pid_t)g_child_pid;
    if (child > 1) {
        kill(child, SIGTERM);
    }
}

static void notify_guard(int32_t old_pid, int32_t new_pid, uint32_t restarts, float recovery_ms) {
    int fd = open(AEB_GUARD_DEV_PATH, O_RDWR);
    if (fd < 0) return;
    aeb_supervisor_msg_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.type = AEB_MSG_SUPERVISOR;
    msg.version = AEB_PROTO_VERSION;
    msg.magic = AEB_PROTO_MAGIC;
    msg.old_pid = old_pid;
    msg.new_pid = new_pid;
    msg.restart_count = restarts;
    msg.recovery_ms = recovery_ms;
    MsgSend(fd, &msg, sizeof(msg), NULL, 0);
    close(fd);
}

int main(int argc, char **argv) {
    signal(SIGINT, handle_sig);
    signal(SIGTERM, handle_sig);

    const char *ai_path = (argc > 1) ? argv[1] : "/tmp/ai_perception";
    uint64_t cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
    if (cps == 0u) cps = 1000000000ULL;
    uint32_t restarts = 0;

    printf("[watchdog_supervisor] Managing %s (cps=%llu)\n", ai_path, (unsigned long long)cps);
    fflush(stdout);

    while (g_running) {
        char *child_argv[] = { (char *)ai_path, NULL };
        pid_t pid = -1;
        int rc = posix_spawn(&pid, ai_path, NULL, NULL, child_argv, environ);
        if (rc != 0) {
            fprintf(stderr, "[watchdog_supervisor] posix_spawn(%s) failed: %s\n", ai_path, strerror(rc));
            usleep(500000);
            continue;
        }
        g_child_pid = pid;
        printf("[watchdog_supervisor] Launched ai_perception (pid=%d, restarts=%u)\n", (int)pid, restarts);
        fflush(stdout);

        int status = 0;
        pid_t w = waitpid(pid, &status, 0);
        g_child_pid = -1;
        if (!g_running) break;

        if (w == pid) {
            uint64_t t_death = ClockCycles();
            restarts++;
            int sig = WIFSIGNALED(status) ? WTERMSIG(status) : 0;
            printf("[watchdog_supervisor] Detected ai_perception exit (old_pid=%d, sig=%d). Respawning...\n",
                   (int)pid, sig);
            fflush(stdout);

            /* Immediate deterministic respawn */
            pid_t new_pid = -1;
            if (posix_spawn(&new_pid, ai_path, NULL, NULL, child_argv, environ) == 0) {
                uint64_t t_back = ClockCycles();
                float rec_ms = (float)(((double)(t_back - t_death) * 1e3) / (double)cps);
                printf("[watchdog_supervisor] Respawned ai_perception (new_pid=%d, recovery=%.2f ms)\n",
                       (int)new_pid, rec_ms);
                fflush(stdout);
                notify_guard((int32_t)pid, (int32_t)new_pid, restarts, rec_ms);

                /* Wait on this respawned instance before looping */
                g_child_pid = new_pid;
                while (g_running) {
                    w = waitpid(new_pid, &status, 0);
                    if (w == new_pid) {
                        uint64_t t_d2 = ClockCycles();
                        restarts++;
                        pid_t np2 = -1;
                        if (g_running && posix_spawn(&np2, ai_path, NULL, NULL, child_argv, environ) == 0) {
                            float rec2 = (float)(((double)(ClockCycles() - t_d2) * 1e3) / (double)cps);
                            printf("[watchdog_supervisor] Respawned ai_perception (new_pid=%d, recovery=%.2f ms)\n",
                                   (int)np2, rec2);
                            fflush(stdout);
                            notify_guard((int32_t)new_pid, (int32_t)np2, restarts, rec2);
                            new_pid = np2;
                            g_child_pid = np2;
                        } else {
                            break;
                        }
                    } else if (errno != EINTR) {
                        break;
                    }
                }
                g_child_pid = -1;
            }
        }
    }

    printf("[watchdog_supervisor] Shutdown cleanly (total_restarts=%u).\n", restarts);
    return EXIT_SUCCESS;
}
