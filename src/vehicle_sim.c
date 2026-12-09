/*
 * QNX AEB-Guard: Closed-Loop 1D Vehicle Dynamics & Scenario Simulator (vehicle_sim)
 *
 * Runs at 100 Hz as an isolated QNX process, exchanging vehicle state and receiving
 * applied braking acceleration from /dev/aeb_guard via synchronous QNX MsgSend IPC.
 *
 * Built-in Scenarios:
 *  1 - Highway Cut-In / Sudden Emergency Stop (100 km/h, dry asphalt mu=0.85, eta=1.00)
 *  2 - Wet Road + Worn Brake Pads (80 km/h, mu=0.45, eta=0.55 -> Abdullah et al. 2024 case)
 *  3 - Urban Pedestrian Pop-Out (50 km/h, sudden stopped obstacle at 22 m)
 */

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <sched.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <sys/neutrino.h>

#include "aeb_proto.h"

#define DT_S 0.010f

static volatile sig_atomic_t g_running = 1;

static void handle_sig(int sig) {
    (void)sig;
    g_running = 0;
}

typedef struct {
    uint32_t scenario_id;
    uint32_t tick;
    float d_m;
    float v_ego;
    float v_lead;
    float mu_road;
    float eta_pad;
    float mass_ratio;
    bool  stopped_hold;
    uint32_t hold_ticks;
    bool  collided;
} sim_state_t;

static void init_scenario(sim_state_t *s, uint32_t id) {
    memset(s, 0, sizeof(*s));
    s->scenario_id = id;
    s->mass_ratio = 1.0f;
    if (id == SCENARIO_WET_WORN_PADS) {
        /* Wet pavement + worn pads (Abdullah et al. 2024): a_max_eff ~ 2.43 m/s^2 */
        s->d_m = 95.0f;
        s->v_ego = 22.2f;  /* 80 km/h */
        s->v_lead = 20.0f;
        s->mu_road = 0.45f;
        s->eta_pad = 0.55f;
    } else if (id == SCENARIO_URBAN_PEDESTRIAN) {
        /* Urban 50 km/h, pedestrian steps out at t=1.5s */
        s->d_m = 55.0f;
        s->v_ego = 13.9f;  /* 50 km/h */
        s->v_lead = 13.9f;
        s->mu_road = 0.80f;
        s->eta_pad = 0.95f;
    } else {
        /* Scenario 1: Highway 100 km/h cut-in / lead vehicle hard stop */
        s->scenario_id = SCENARIO_HIGHWAY_CUTIN;
        s->d_m = 72.0f;
        s->v_ego = 27.8f;  /* 100 km/h */
        s->v_lead = 26.5f;
        s->mu_road = 0.85f;
        s->eta_pad = 1.00f;
    }
}

static void step_lead_vehicle(sim_state_t *s) {
    float t = (float)s->tick * DT_S;
    if (s->scenario_id == SCENARIO_HIGHWAY_CUTIN) {
        /* Lead cruises 1.5s, then slams brakes (-6.5 m/s^2) to full stop */
        if (t >= 1.5f && s->v_lead > 0.0f) {
            s->v_lead -= 6.5f * DT_S;
            if (s->v_lead < 0.0f) s->v_lead = 0.0f;
        }
    } else if (s->scenario_id == SCENARIO_WET_WORN_PADS) {
        /* Lead brakes hard (-5.0 m/s^2) after 1.0s on wet road */
        if (t >= 1.0f && s->v_lead > 0.0f) {
            s->v_lead -= 5.0f * DT_S;
            if (s->v_lead < 0.0f) s->v_lead = 0.0f;
        }
    } else if (s->scenario_id == SCENARIO_URBAN_PEDESTRIAN) {
        /* Sudden pedestrian pop-out at t=1.5s at 24 m distance */
        if (s->tick == 150u) {
            s->d_m = 24.0f;
            s->v_lead = 0.0f;
        }
    }
}

int main(int argc, char **argv) {
    signal(SIGINT, handle_sig);
    signal(SIGTERM, handle_sig);

    uint32_t initial_sc = SCENARIO_HIGHWAY_CUTIN;
    bool loop_forever = true;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--scenario") == 0 && i + 1 < argc) {
            initial_sc = (uint32_t)atoi(argv[++i]);
        } else if (strcmp(argv[i], "--once") == 0) {
            loop_forever = false;
        }
    }

    /* Priority 25: above low-prio AI (8), below safety-critical aeb_guard RT loop (40) */
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = 25;
    sched_setscheduler(0, SCHED_FIFO, &sp);

    int fd = -1;
    for (int attempt = 0; attempt < 50 && g_running; attempt++) {
        fd = open(AEB_GUARD_DEV_PATH, O_RDWR);
        if (fd >= 0) break;
        usleep(100000);
    }
    if (fd < 0) {
        perror("[vehicle_sim] Failed to open /dev/aeb_guard");
        return EXIT_FAILURE;
    }

    sim_state_t s;
    init_scenario(&s, initial_sc);
    uint32_t last_sc_seq = 0;

    printf("[vehicle_sim] Started closed-loop 100 Hz simulator (scenario=%u, loop=%d)\n",
           s.scenario_id, loop_forever ? 1 : 0);
    fflush(stdout);

    struct timespec next_ts;
    clock_gettime(CLOCK_MONOTONIC, &next_ts);

    while (g_running) {
        step_lead_vehicle(&s);

        aeb_sim_state_msg_t msg;
        memset(&msg, 0, sizeof(msg));
        msg.type = AEB_MSG_SIM_STATE;
        msg.version = AEB_PROTO_VERSION;
        msg.magic = AEB_PROTO_MAGIC;
        msg.tick = s.tick;
        msg.scenario_id = s.scenario_id;
        msg.collision_flag = (s.d_m <= 0.1f && !s.collided) ? 1u : 0u;
        if (msg.collision_flag) s.collided = true;
        msg.distance_m = s.d_m;
        msg.ego_speed_mps = s.v_ego;
        msg.lead_speed_mps = s.v_lead;
        msg.mu_road = s.mu_road;
        msg.eta_pad = s.eta_pad;
        msg.mass_ratio = s.mass_ratio;

        aeb_sim_reply_t rep;
        memset(&rep, 0, sizeof(rep));
        if (MsgSend(fd, &msg, sizeof(msg), &rep, sizeof(rep)) == 0 && rep.magic == AEB_PROTO_MAGIC) {
            if (rep.scenario_seq != last_sc_seq && rep.requested_scenario != 0) {
                last_sc_seq = rep.scenario_seq;
                init_scenario(&s, rep.requested_scenario);
                clock_gettime(CLOCK_MONOTONIC, &next_ts);
                printf("[vehicle_sim] Reset to scenario %u\n", s.scenario_id);
                fflush(stdout);
                continue;
            }
            if (rep.override_mu > 0.0f) s.mu_road = rep.override_mu;
            if (rep.override_eta > 0.0f) s.eta_pad = rep.override_eta;

            /* Physically bound applied deceleration by road/pad physics */
            float a_phys_max = s.mu_road * s.eta_pad * 9.80665f;
            float a = isfinite(rep.applied_accel_mps2) ? rep.applied_accel_mps2 : -a_phys_max;
            if (a < -a_phys_max) a = -a_phys_max;
            if (a > 2.5f) a = 2.5f;

            /* Semi-implicit Euler 1D longitudinal physics */
            s.v_ego += a * DT_S;
            if (s.v_ego < 0.0f) s.v_ego = 0.0f;
            s.d_m += (s.v_lead - s.v_ego) * DT_S;
            if (s.d_m < 0.0f) {
                s.d_m = 0.0f;
                s.v_ego = 0.0f;
            }
        }

        s.tick++;

        /* Once ego vehicle comes to a safe stop (or collides), hold briefly then cycle */
        if ((s.v_ego <= 0.05f && s.v_lead <= 0.05f && s.tick > 180u) || s.collided) {
            s.hold_ticks++;
            if (s.hold_ticks == 1u) {
                printf("[vehicle_sim] Scenario %u finished at tick=%u: final_d=%.2f m, collided=%d\n",
                       s.scenario_id, s.tick, s.d_m, s.collided ? 1 : 0);
                fflush(stdout);
            }
            if (!loop_forever && s.hold_ticks >= 50u) break;
            if (s.hold_ticks >= 250u) {
                init_scenario(&s, s.scenario_id);
            }
        }

        /* Sleep until next 10 ms boundary */
        next_ts.tv_nsec += 10000000L;
        if (next_ts.tv_nsec >= 1000000000L) {
            next_ts.tv_sec += 1;
            next_ts.tv_nsec -= 1000000000L;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_ts, NULL);
    }

    close(fd);
    return EXIT_SUCCESS;
}
