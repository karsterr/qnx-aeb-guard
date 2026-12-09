# QNX AEB-Guard

**Deterministic Microkernel Safety Kernel & Synergistic Simplex Runtime Assurance for Automotive Edge AI on QNX 8.0**

> **QNX Global Hackathon 2026** — *Automotive & Mobility* Track  
> Targeting **Best Use of QNX-Specific Tech** & **Best Codelab / Tutorial** (`docs/CODELAB.md`)

[![CI: C99 Safety Tests & Cockpit](https://github.com/karsterr/qnx-aeb-guard/actions/workflows/ci.yml/badge.svg)](https://github.com/karsterr/qnx-aeb-guard/actions/workflows/ci.yml)
[![Platform: QNX SDP 8.0 (x86_64 & aarch64le)](https://img.shields.io/badge/RTOS-QNX%20SDP%208.0%20(x86__64%20%26%20aarch64le)-285c70?style=flat-square)](#where-to-find-the-qnx-80-connection)
[![Language: Pure C99 / GNU11](https://img.shields.io/badge/Core-Pure%20C99%20%2F%20GNU11-5d9e78?style=flat-square)](#repository-layout)
[![Collisions: 0 / 14 Live Trials](https://img.shields.io/badge/Live%20Safety-0%20Collisions%20(14%2F14)-5d9e78?style=flat-square)](#live-qnx-80-benchmark-results)
[![Codelab: Standalone Tutorial](https://img.shields.io/badge/Codelab-docs%2FCODELAB.md-769da0?style=flat-square)](docs/CODELAB.md)
[![Demo: YouTube (1:52)](https://img.shields.io/badge/Demo-YouTube%20(1%3A52)-c4534d?style=flat-square)](https://youtu.be/SujrVpIxgfI)
[![License: MIT](https://img.shields.io/badge/License-MIT-353535?style=flat-square)](LICENSE)

- **Demo Video (1080p60, 1:52 — under 3 min):** [https://youtu.be/SujrVpIxgfI](https://youtu.be/SujrVpIxgfI)
- **Standalone Developer Codelab:** [`docs/CODELAB.md`](docs/CODELAB.md)
- **QNX Platform & Toolchain:** **QNX SDP 8.0** · Targets: **QEMU-KVM `x86_64`** (live-verified) & **ARM `aarch64le` / Raspberry Pi 5** (0-warning cross-compile verified) · Compiler: **`qcc`** · License: **[MIT](LICENSE)**

---

## Executive Summary

Modern Automatic Emergency Braking (AEB) stacks pair probabilistic Edge-AI perception models with safety-critical braking actuators. Yet recent 2022–2026 automotive safety literature reveals four failure modes that defeat conventional AEB and classical Simplex designs:

1. **Unilateral Latching Pathology** — Classical Simplex permanently locks into conservative failsafe after a single transient glitch, wasting the AI controller even after recovery (*Shojaei, 2026; Bansal et al., 2026*).
2. **Latency Blindness (*SlowPerception*)** — 200 ms+ perception tail-latency attacks cause collisions even when predictions are nominally accurate (*Ma et al., ACM CCS 2026*).
3. **Plant-Model Mismatch & Asymmetric Braking** — Dry-asphalt TTC rules collide on wet pavement with worn brake pads ($\mu = 0.45,\ \eta_{\text{pad}} = 0.55 \Rightarrow a_{\max,\text{eff}} = 2.43\text{ m/s}^2$, >3.4× longer stopping distance; *Abdullah et al., 2024*).
4. **Overconfident Hallucinations & Silent Bit-Flips** — DRAM bit-flips or out-of-distribution inputs cause DNNs to report "road clear" (`risk = 0.01`) or `NaN` during imminent hazards (*Zhao et al., 2026; Cui et al., 2026*).

**QNX AEB-Guard** solves all four inside a **4-process, pure C99/GNU11 QNX 8.0 microkernel architecture** verified live on QNX 8.0 (QEMU-KVM) with a zero-dependency Web Digital Cockpit and automated benchmark harness:

- **0 Collisions across 14/14 live QNX 8.0 trials** (Highway Cut-In, Wet Road + Worn Brake Pads, Urban Pedestrian Pop-Out, and 4 live fault-injection modes).
- **8.5× higher RTAEval AI utilization** (`44.3%` vs `5.2%` for classical Latching Simplex) with safe hysteresis-guarded reverse switching.
- **3.98 µs median / 50.14 µs p99** 100 Hz `SCHED_FIFO` prio-40 loop jitter and **3.20 µs median** QNX `MsgSend` IPC latency **even while `ai_perception` pegs CPU at 100%** (0 missed 10 ms deadlines).
- **0.50–0.60 ms `SIGKILL` self-healing respawn** measured via hardware `ClockCycles()` in `watchdog_supervisor` with zero braking interruption.

---

## System Architecture

```mermaid
flowchart LR
    subgraph QNX["QNX 8.0 Microkernel Target (x86_64 QEMU-KVM, 2 vCPU)"]
        direction TB
        subgraph GUARD["aeb_guard (Trusted Computing Base — Resource Manager)"]
            RT["Thread 2: RT Safety Kernel<br/>SCHED_FIFO prio 40 · Private Channel<br/>100 Hz Timer Pulse + ClockCycles()"]
            DISP["Thread 1: Dispatch & IPC<br/>/dev/aeb_guard · /dev/aeb_guard_ismr<br/>MsgReceive (0x401..0x404)"]
            NET["Threads 3–4: io-sock TCP<br/>:9000 Telemetry (20 Hz)<br/>:9001 Control & Faults"]
            SLOG["slog2 + 128-Event<br/>UN GTR ISMR Ring Buffer"]
            RT <-->|"pthread_mutex<br/>O(1) shared ctx"| DISP
            DISP --> SLOG
            RT --> SLOG
            DISP <--> NET
        end

        AI["ai_perception (Isolated MMU Process)<br/>SCHED_RR prio 8<br/>Pure C99 MLP (6→24→12→2) + O(1) OOD Z-norm<br/>Fault Hooks: CPU_STRESS / SLOW / BITFLIP"]
        SIM["vehicle_sim (Closed-Loop vECU)<br/>SCHED_FIFO prio 25 · 100 Hz<br/>1D Longitudinal Physics + 3 SOTIF Scenarios"]
        WD["watchdog_supervisor<br/>waitpid() + posix_spawn()<br/>ClockCycles() Recovery Timer"]

        AI <-->|"Synchronous MsgSend()<br/>0x401 + CRC32 + Synergistic Reply"| DISP
        SIM <-->|"Synchronous MsgSend()<br/>0x402 State ↔ Applied Brake"| DISP
        WD -.->|"Monitor & Sub-ms Respawn"| AI
        WD -->|"MsgSend() 0x404<br/>Recovery Telemetry"| DISP
    end

    subgraph HOST["Linux Host (Zero-Dependency Python 3 Stdlib)"]
        SRV["dashboard/server.py<br/>TCP Bridge + SSE (/events)<br/>REST (/api/status, /api/cmd, /api/ismr)"]
        UI["dashboard/index.html<br/>2D ADAS HUD · Jitter/CBF Scopes<br/>4 Chaos Buttons · ISMR JSONL Export"]
        BENCH["scripts/run_benchmarks.py<br/>Live Exp A / B / C + SVG Charts"]
    end

    NET <-->|"QEMU SLIRP HostFwd<br/>127.0.0.1:9000 & :9001"| SRV
    SRV <--> UI
    NET <-->|"127.0.0.1:9000 & :9001"| BENCH
```

---

## Where to Find the QNX 8.0 Connection

Every QNX 8.0 microkernel primitive in **QNX AEB-Guard** is directly inspectable at the exact files and symbols below:

| QNX 8.0 Capability | Exact Source File | Key Symbols & Entry Points |
|---|---|---|
| **User-space Resource Manager (`/dev/aeb_guard`, `/dev/aeb_guard_ismr`)** | [`src/aeb_guard.c`](src/aeb_guard.c) | `dispatch_create()`, `iofunc_func_init()`, `iofunc_attr_init()`, `resmgr_attach()`, `io_read_handler()`, `MsgReply()` + `_RESMGR_NOREPLY` |
| **Synchronous Microkernel IPC (`0x401`..`0x404`)** | [`include/aeb_proto.h`](include/aeb_proto.h), [`src/aeb_guard.c`](src/aeb_guard.c), [`src/ai_perception.c`](src/ai_perception.c), [`src/vehicle_sim.c`](src/vehicle_sim.c), [`src/watchdog_supervisor.c`](src/watchdog_supervisor.c) | `message_attach()`, `ipc_msg_handler()`, `MsgSend()`, `MsgReply()`, `MsgError()`, `aeb_checksum32()` |
| **Private Channel + Priority-40 Timer Pulses (100 Hz)** | [`src/aeb_guard.c`](src/aeb_guard.c) | `rt_control_thread()`, `ChannelCreate(_NTO_CHF_PRIVATE)`, `ConnectAttach()`, `SIGEV_PULSE_INIT()`, `timer_create()`, `MsgReceivePulse()` |
| **Preemptive Mixed-Criticality Scheduling (`40f` > `25f` > `8r`)** | [`src/aeb_guard.c`](src/aeb_guard.c), [`src/vehicle_sim.c`](src/vehicle_sim.c), [`src/ai_perception.c`](src/ai_perception.c) | `pthread_attr_setschedpolicy(..., SCHED_FIFO)` (prio 40), `sched_setscheduler(0, SCHED_FIFO, 25)`, `sched_setscheduler(0, SCHED_RR, 8)` |
| **Hardware-Cycle Timing (Jitter, AoI, IPC, Respawn)** | [`src/aeb_guard.c`](src/aeb_guard.c), [`src/ai_perception.c`](src/ai_perception.c), [`src/watchdog_supervisor.c`](src/watchdog_supervisor.c) | `ClockCycles()`, `SYSPAGE_ENTRY(qtime)->cycles_per_sec` |
| **MMU Process Isolation & Sub-ms Self-Healing Watchdog** | [`src/watchdog_supervisor.c`](src/watchdog_supervisor.c) | `posix_spawn()`, `waitpid()`, `notify_guard()` (`AEB_MSG_SUPERVISOR`) |
| **Lock-Free Structured System Logging (`slog2`)** | [`src/aeb_guard.c`](src/aeb_guard.c) | `slog2_register()`, `slog2f()` (`slog2info -b aeb_guard`) |
| **`io-sock` Networking & Rootless QEMU-KVM Deployment** | [`src/aeb_guard.c`](src/aeb_guard.c), [`Makefile`](Makefile), [`scripts/build-qnx-vm.sh`](scripts/build-qnx-vm.sh), [`scripts/deploy-qnx.sh`](scripts/deploy-qnx.sh) | `-lsocket`, `tcp_telem_thread()` (`:9000`), `tcp_ctrl_thread()` (`:9001`), `qcc -Vgcc_ntox86_64` / `-Vgcc_ntoaarch64le`, `mkqnximage` |

---

## Real-Time Web Safety Workbench Cockpit

Zero-dependency Python 3 stdlib bridge (`dashboard/server.py`) + single-file HTML5 instrumentation workbench (`dashboard/index.html`) streaming live 20 Hz SSE telemetry from QNX 8.0 over `io-sock` (`:9000` / `:9001`):

### Nominal Highway Cut-In (`AI_NOMINAL` — Carbon Paper Dark Theme)
![Web Safety Workbench — Nominal Highway Cut-In (Dark)](docs/assets/cockpit-dark-nominal.png)

### Active Fault Injection: `SLOW_PERCEPTION` (+210 ms) on Wet Road + Worn Brake Pads (`FAILSAFE_OVERRIDE`)
![Web Safety Workbench — SlowPerception Fault on Wet + Worn Pads (Dark)](docs/assets/cockpit-dark-fault.png)

### Urban Pedestrian Pop-Out (`GUARDED_BLEND` — Light Paper Theme)
![Web Safety Workbench — Urban Pedestrian Pop-Out (Light)](docs/assets/cockpit-light.png)

---

## Why QNX 8.0 Over Linux?

Monolithic kernels (even with `PREEMPT_RT`) suffer from cross-core kernel lock interference and heavy driver coupling (*Deng et al., IEEE RTSS 2024; Ye et al., 2023*). QNX 8.0's true microkernel lets us enforce **ISO 26262 Freedom from Interference (FFI)** natively with minimal TCB code:

| QNX 8.0 Primitive Used | Where in Codebase | Why It Matters Over Standard Linux |
|---|---|---|
| **User-space Resource Manager (`resmgr_attach`, `iofunc`)** | `src/aeb_guard.c` (`/dev/aeb_guard`, `/dev/aeb_guard_ismr`) | Exposes live safety telemetry and UN GTR ISMR black-box logs as native POSIX device files in user space—zero kernel modules, zero kernel panics on fault. |
| **Synchronous Microkernel IPC (`MsgSend` / `MsgReceive` / `MsgReply`)** | `include/aeb_proto.h`, `src/aeb_guard.c`, `src/ai_perception.c`, `src/vehicle_sim.c` | Zero-broker, priority-inheriting client-server messaging directly over the `/dev/aeb_guard` fd (`3.20 µs` median RTT under load; *Becker et al., IEEE RTAS 2023*). |
| **Private Channel + Priority Timer Pulses (`ChannelCreate(_NTO_CHF_PRIVATE)`, `SIGEV_PULSE_INIT`, `MsgReceivePulse`)** | `src/aeb_guard.c` (`rt_control_thread`) | Isolates the 100 Hz safety loop from I/O, networking, and POSIX signal hazards; delivers priority-40 pulses directly into a private channel. |
| **Deterministic Real-Time Scheduling (`SCHED_FIFO` prio 40 vs `25` vs `SCHED_RR` prio `8`)** | `aeb_guard` (`40f`), `vehicle_sim` (`25f`), `ai_perception` (`8r`) | Strict preemptive hierarchy guarantees low-priority AI CPU bursts cannot delay the safety kernel. |
| **Hardware-Cycle Timing (`ClockCycles()`, `SYSPAGE_ENTRY(qtime)`)** | `src/aeb_guard.c`, `src/ai_perception.c`, `src/watchdog_supervisor.c` | Nanosecond-resolution, syscall-free timestamping for loop jitter, Age-of-Information (AoI), IPC latency, and respawn timing. |
| **Process MMU Isolation + `posix_spawn()` Watchdog** | `src/watchdog_supervisor.c` | `SIGKILL` or memory corruption in `ai_perception` cannot touch `aeb_guard`'s address space; `watchdog_supervisor` respawns a clean PID in `0.50–0.60 ms`. |
| **Structured System Logging (`slog2_register`, `slog2f`)** | `src/aeb_guard.c` (`ismr` ring buffer) | Lock-free, persistent kernel-assisted circular logging inspected live via `slog2info -b aeb_guard`. |
| **Modern `io-sock` Networking Stack** | `src/aeb_guard.c` (`:9000` / `:9001`) | Low-priority TCP telemetry/control threads isolated cleanly from the `40f` RT control thread. |

---

## Four Literature-Backed Architectural Differentiators

Grounded in a systematic review of **81 peer-reviewed papers and standards (2019–2026)** across Simplex/RTA, QNX mixed-criticality, SOTIF, perception monitoring, and UN GTR ISMR:

### 1. 3-State Synergistic Simplex FSM with Recovery-Deadline & Safe Reverse Switching
- **Gap solved:** Eliminates classical Simplex's *unilateral latching* pathology (*Bansal et al., 2026; Shojaei, 2026; Phan et al., 2019; Nigam & Talcott, 2023*).
- **Design (`src/aeb_guard.c`):** Bidirectional IPC feeds live safety margin $h(x)$ back to `ai_perception`. Rather than binary hard switching, `aeb_guard` runs a 3-state FSM (`AI_NOMINAL` $\leftrightarrow$ `GUARDED_BLEND` $\leftrightarrow$ `FAILSAFE_OVERRIDE`):
  - **Recovery-Deadline (30 ms / 3 ticks):** Absorbs single-frame transients and sub-ms AI respawns smoothly in `GUARDED_BLEND` when $h(x) > 0$.
  - **Anti-Chattering Reverse Switching:** Returns `FAILSAFE_OVERRIDE → GUARDED_BLEND → AI_NOMINAL` only when $h(x) > h_{\text{reenter}}\ (8.0\text{ m})$ AND `ai_perception` passes `20` consecutive healthy ticks (`200 ms`), ramped smoothly over `50 ms`.
  - **Live RTAEval Toggle (`MODE LATCHING` / `MODE SYNERGISTIC`):** Enables apples-to-apples benchmarking (*Miller et al., RTAEval 2023*).

### 2. Velocity-Adaptive Age-of-Information (AoI) Shield + TCB Physics-Consistency & Bit-Flip Monitor
- **Gap solved:** Defends against *SlowPerception* latency attacks (*Ma et al., ACM CCS 2026*) and silent DNN bit-flips / overconfident OOD hallucinations (*Zhao et al., STAFI 2026; Xu et al., 2025; Jackson et al., 2021; Abrar & Hariri, 2023*).
- **Design:** Every AI IPC packet carries a `ClockCycles()` timestamp, FNV-1a/CRC32 integrity checksum (`offsetof(..., crc32)`), and constant-time normalized OOD distance ($z_{\text{OOD}}$). `aeb_guard` enforces:
  $$\text{AoI}_{\max}(v) = \operatorname{clamp}\!\left(\frac{0.60\text{ m}}{\max(v_{\text{ego}}, 1.0)},\ 15\text{ ms},\ 60\text{ ms}\right)$$
  plus TCB checks for `CRC_ERROR`, `NaN`/`Inf`/out-of-range (`BITFLIP_NUMERIC`), `OOD_HIGH` ($z > 3.5$), and `HALLUCINATION` (AI claiming low risk & non-braking while kinematic TTC or CBF margin indicates imminent collision).

### 3. Closed-Form Asymmetric Delay-Aware 1D Control Barrier Function (Dynamic $\mu$ & Brake-Pad Wear)
- **Gap solved:** Eliminates iterative QP tail-latency (*Cui et al., 2026*) and plant-model mismatch on wet roads with worn brake pads (*Abdullah et al., 2024; Molnar et al., 2022; Santini et al., 2021; Ko et al., 2024; Li & Qiu, 2025*).
- **Design ($O(1)$, <2 µs, zero solver loops):**
  $$a_{\max,\text{eff}} = \operatorname{clamp}\!\left(\mu \cdot \eta_{\text{pad}} \cdot \frac{m_{\text{nom}}}{m_{\text{eff}}} \cdot g,\ 1.5,\ 9.8\right), \quad a_{\text{lead},\max} = \operatorname{clamp}(1.15\,\mu g,\ a_{\max,\text{eff}},\ 9.8)$$
  $$\tau_{\text{eff}} = 0.030 + \operatorname{clamp}(\text{AoI},\ 0,\ 0.25), \quad h(x) = d - d_{\min} - \max\!\left(0,\ v_{\text{ego}}\tau_{\text{eff}} + \frac{v_{\text{ego}}^2}{2a_{\max,\text{eff}}} - \frac{v_{\text{lead}}^2}{2a_{\text{lead},\max}}\right)$$
  Explicitly modeling asymmetric braking ($a_{\text{lead},\max}$ vs degraded $a_{\max,\text{eff}}$) prevents the >40 m stopping-distance underestimation that causes collisions when ego has worn pads (`eta=0.55`) behind a healthy lead vehicle on wet asphalt (`mu=0.45`). Inside $0 < h < 6.0\text{ m}$, the analytical Lie-derivative condition $\dot{h} + \gamma h \ge 0$ yields smooth graded deceleration $a_{\text{safe}}$ directly in closed form.

### 4. 4-Mode Chaos Fault Injection & UN GTR ISMR / TRL PPR2017 Black-Box Audit Log
- **Gap solved:** Implements practical continuous safety evidence per the June 2026 UN GTR ADS **In-Service Monitoring and Reporting (ISMR)** mandate (*Shah, 2026; Donà et al., 2026; Chapman TRL PPR2017, 2022; Abboush et al., 2024*).
- **Design:** Every FSM transition, AoI breach, bit-flip, hallucination, and AI crash/respawn is logged with `ClockCycles()`, headway, speed, $h(x)$, AoI, jitter, and PID into both QNX `slog2` and `/dev/aeb_guard_ismr`, exportable in one click as NDJSON (`/api/ismr.jsonl`).

---

## Live QNX 8.0 Benchmark Results

> All metrics below were collected **live on QNX 8.0.0 x86_64** (QEMU-KVM, 2 vCPU, 1 GB RAM) via [`scripts/run_benchmarks.py`](scripts/run_benchmarks.py). Raw measurements are archived in [`docs/benchmarks/results.json`](docs/benchmarks/results.json) and [`docs/benchmarks/summary.md`](docs/benchmarks/summary.md).

### Experiment A — RTAEval: Classical `LATCHING` vs `SYNERGISTIC` Reverse-Switching Simplex

Identical 20-second Highway Cut-In workload injected with 3 consecutive faults (`SLOW_PERCEPTION` +210 ms, `BITFLIP` NaN/Hallucination, `SIGKILL` AI crash):

| Metric | Classical `LATCHING` Simplex | `SYNERGISTIC` Reverse-Switching (Ours) |
|---|---:|---:|
| **RTAEval AC Utilization (%)** | 5.2% | **44.3% (8.5× higher)** |
| **Control Share (`AI_NOMINAL` / `BLEND` / `FAILSAFE`)** | 5.3% / 0.0% / 94.7% | **43.7% / 30.8% / 25.4%** |
| **Collisions** | 0 | **0** |
| **Minimum Headway (m)** | 2.50 m | **2.50 m** |
| **Watchdog `SIGKILL` Respawn (`ClockCycles()`)** | 0.70 ms | **0.50 ms** |
| **Reverse-Switch after `SLOW_PERCEPTION` Clear** | ∞ (Permanently Latched) | **374.0 ms** (200 ms streak + 50 ms ramp) |
| **Recovery after `SIGKILL` Crash** | ∞ (Permanently Latched) | **52.0 ms** (absorbed within 30 ms Recovery-Deadline) |

![Experiment A — RTAEval Comparison](docs/benchmarks/rtaeval_comparison.svg)

### Experiment B — ISO 26262 FFI: QNX 8.0 `SCHED_FIFO` Priority-40 Jitter & `MsgSend` IPC

15-second live runs (~1,500 ticks at 100 Hz / 10,000 µs period) comparing nominal operation vs `ai_perception` (`SCHED_RR prio 8`) pegging CPU at 100%:

| Condition | Jitter p50 (µs) | Jitter p95 (µs) | Jitter p99 (µs) | Jitter Max (µs) | `MsgSend` IPC p50 (µs) | `MsgSend` IPC p95 (µs) | 10 ms Deadlines Missed |
|---|---:|---:|---:|---:|---:|---:|---:|
| **Idle / Nominal AI** | 50.51 | 340.28 | 506.60 | 830.23 | 11.10 | 22.20 | **0** |
| **AI `CPU_STRESS` (prio 8)** | **3.98** | **21.73** | **50.14** | **152.49** | **3.20** | **11.00** | **0** |

> **Virtualization & CPU C-State Honesty Note (*Gao et al., 2026*):** Under light idle load in QEMU-KVM, the Linux host vCPU enters deep C-states (`HLT` VM-exit wakeup latency ~50–500 µs). Under active `CPU_STRESS`, the vCPU stays in C0 turbo and QNX 8.0's `SCHED_FIFO` priority-40 timer pulse preempts the priority-8 AI loop in **`3.98 µs` median / `50.14 µs` p99** with **0 missed 10 ms deadlines** and **0 collisions**.

![Experiment B — QNX 8.0 Jitter & IPC FFI](docs/benchmarks/qnx_jitter_ffi.svg)

### Experiment C — SOTIF & Fault-Tolerance Validation Matrix (All 3 Scenarios + 4 Fault Modes)

| Trial | Scenario | Fault | $\mu$ / $\eta_{\text{pad}}$ | $a_{\max,\text{eff}}$ (m/s²) | Min Headway (m) | Max AoI (ms) | Respawn (ms) | Collisions |
|---|---:|---|---:|---:|---:|---:|---:|---:|
| Sc1: Highway Cut-In (Nominal) | 1 | `NONE` | 0.85 / 1.00 | 8.34 | **2.53** | 10.1 | — | **0** |
| Sc2: Wet+Worn Pads (Nominal) | 2 | `NONE` | 0.45 / 0.55 | 2.43 | **2.50** | 10.6 | — | **0** |
| Sc3: Urban Pedestrian (Nominal) | 3 | `NONE` | 0.80 / 0.95 | 7.45 | **2.52** | 10.1 | — | **0** |
| Fault: `CPU_STRESS` (Sc2 Wet+Worn) | 2 | `FAULT CPU_STRESS` | 0.45 / 0.55 | 2.43 | **2.50** | 10.4 | — | **0** |
| Fault: `SLOW_PERCEPTION` (Sc1 +210ms) | 1 | `FAULT SLOW_PERCEPTION` | 0.85 / 1.00 | 8.34 | **2.52** | 431.0 | — | **0** |
| Fault: `BITFLIP` Hallucination (Sc3) | 3 | `FAULT BITFLIP` | 0.80 / 0.95 | 7.45 | **2.52** | 10.1 | — | **0** |
| Fault: `SIGKILL` AI Crash (Sc1) | 1 | `FAULT KILL_AI` | 0.85 / 1.00 | 8.34 | **2.53** | 10.7 | **0.60** | **0** |
| Fault: `SLOW_PERCEPTION` (Sc2 Wet) | 2 | `FAULT SLOW_PERCEPTION` | 0.45 / 0.55 | 2.43 | **2.51** | 432.3 | — | **0** |
| Fault: `BITFLIP` Hallucination (Sc2) | 2 | `FAULT BITFLIP` | 0.45 / 0.55 | 2.43 | **2.50** | 10.3 | — | **0** |
| Fault: `SIGKILL` AI Crash (Sc2 Wet) | 2 | `FAULT KILL_AI` | 0.45 / 0.55 | 2.43 | **2.50** | 10.5 | **0.60** | **0** |

![Experiment C — SOTIF & Fault Tolerance Matrix](docs/benchmarks/scenarios_safety.svg)

---

## Edge AI Perception Model (`ml/` → `include/ai_weights.h`)

`ml/train_aeb_mlp.py` trains a compact **6 → 24 → 12 → 2** Multi-Layer Perceptron (ReLU hidden layers, Sigmoid risk head + Tanh braking head) on 20,000 physics-grounded kinematic + adhesion scenarios and exports weights plus feature normalization statistics directly to pure C99 (`include/ai_weights.h`) for deterministic `<5 µs` inference and $O(1)$ OOD Z-norm distance inside QNX 8.0 (`src/ai_perception.c`).

| Dataset Split & Metric (`ml/training_metrics.json`) | Value |
|---|---:|
| Train / Validation / Test Samples | `16,000` / `2,000` / `2,000` |
| Architecture | `6-24-12-2 MLP (ReLU / Sigmoid+Tanh)` |
| Test Risk MAE | **`0.0137`** |
| Test Risk F1 (@ threshold 0.5) | **`0.9845`** |
| Test Deceleration MAE | **`0.2405 m/s²`** |
| Test Deceleration $R^2$ | **`0.9824`** |

---

## Reproducible Quickstart (QNX SDP 8.0 + QEMU-KVM)

> Want the full line-by-line walkthrough with QNX header/IPC/`ETXTBSY`/SLIRP pitfalls explained? Read our standalone tutorial: **[`docs/CODELAB.md`](docs/CODELAB.md)**.

### Prerequisites
- Linux x86_64 host with `/dev/kvm` and `qemu-system-x86_64`
- **QNX SDP 8.0** installed (e.g. `~/qnx800/qnxsdp-env.sh`, free non-commercial license available from QNX)
- Python 3.10+ (stdlib only — zero `pip` dependencies for the cockpit and benchmarks; NumPy optional only if retraining `ml/train_aeb_mlp.py`)

### 0. Run Host C99 Safety Tests (No QNX SDP Required)
Verify the shared pure-C99 safety core (`src/aeb_safety_core.c`) and C99 MLP inference (`include/aeb_mlp.h`) across **37 deterministic unit & fault-injection scenarios** with `ASan + UBSan` and `-Wall -Wextra -Werror`:
```bash
make test-host
python3 tests/test_python_smoke.py
```

### 1. Build & Boot the QNX 8.0 QEMU-KVM Image (or Cross-Compile for ARM `aarch64le`)
```bash
source ~/qnx800/qnxsdp-env.sh
# Cross-compile for QEMU-KVM x86_64 (default) or Raspberry Pi 5 / ARM aarch64le:
make ARCH=gcc_ntox86_64
make clean && make ARCH=gcc_ntoaarch64le

# Build & launch rootless QNX 8.0 x86_64 QEMU-KVM target:
./scripts/build-qnx-vm.sh ~/.ssh/id_ed25519.pub
./scripts/run-qnx-vm.sh
```
*(QEMU launches headless with rootless SLIRP forwarding: SSH `:2222 → :22`, telemetry `:9000 → :9000`, control `:9001 → :9001`.)*

### 2. Cross-Compile & Deploy the 4-Process QNX 8.0 Stack
```bash
source ~/qnx800/qnxsdp-env.sh
QNX_SSH_KEY=~/.ssh/id_ed25519 ./scripts/deploy-qnx.sh 1
```
Verify live processes & QNX Resource Manager devices:
```bash
ssh -i ~/.ssh/id_ed25519 -p 2222 root@127.0.0.1 'cat /dev/aeb_guard && slog2info -b aeb_guard | tail -n 5'
```

### 3. Launch the Real-Time Web Digital Cockpit
```bash
python3 dashboard/server.py
# Open http://127.0.0.1:8080
```
- Watch live 20 Hz SSE telemetry, dynamic CBF stopping envelope, QNX `ClockCycles()` jitter oscilloscope, and `MsgSend` IPC latency.
- Trigger any of the 4 live chaos faults (`CPU_STRESS`, `SLOW_PERCEPTION`, `BITFLIP`, `KILL_AI`), drag road adhesion ($\mu$) and brake-pad ($\eta$) sliders, toggle `SYNERGISTIC` vs `LATCHING`, and export the **UN GTR ISMR JSONL** black-box audit log.

### 4. Reproduce the Live QNX 8.0 Benchmark Suite
```bash
python3 scripts/run_benchmarks.py
```
Regenerates `docs/benchmarks/results.json`, `docs/benchmarks/summary.md`, and all three SVG charts directly from your running QNX 8.0 VM.

To cleanly shut down the VM:
```bash
./scripts/stop-qnx-vm.sh
```

---

## Repository Layout

```text
qnx-aeb-guard/
├── .github/workflows/
│   └── ci.yml                   # GitHub Actions CI: C99 ASan/UBSan tests + Python/bash checks
├── include/
│   ├── aeb_proto.h              # Shared QNX MsgSend binary structs + FNV-1a checksum
│   ├── aeb_safety_core.h        # Shared OS-independent C99 CBF + AoI + Synergistic FSM API
│   ├── aeb_mlp.h                # Shared C99 6-24-12-2 MLP inference + O(1) OOD Z-norm
│   └── ai_weights.h             # Pure C99 exported 6-24-12-2 MLP weights + OOD stats
├── src/
│   ├── aeb_safety_core.c        # Pure C99 safety kernel shared by QNX target & host test suite
│   ├── aeb_guard.c              # /dev/aeb_guard + /dev/aeb_guard_ismr resmgr, 100 Hz prio-40, io-sock
│   ├── ai_perception.c          # Isolated SCHED_RR prio-8 Edge AI inference + fault hooks
│   ├── vehicle_sim.c            # Isolated SCHED_FIFO prio-25 100 Hz closed-loop 1D vehicle simulator
│   └── watchdog_supervisor.c    # waitpid() + posix_spawn() sub-ms AI self-healing supervisor
├── tests/
│   ├── test_aeb_safety.c        # 37 deterministic C99 unit & fault-injection tests (ASan/UBSan)
│   └── test_python_smoke.py     # Zero-dependency dashboard TCP/SSE/REST & SVG XML smoke tests
├── ml/
│   ├── train_aeb_mlp.py         # Physics dataset generator + MLP trainer -> include/ai_weights.h
│   └── training_metrics.json    # Verified holdout evaluation metrics
├── dashboard/
│   ├── server.py                # Zero-dependency Python 3 TCP/SSE/REST cockpit bridge
│   └── index.html               # Real-time 2D ADAS HUD, oscilloscopes, fault controls, ISMR export
├── scripts/
│   ├── build-qnx-vm.sh          # mkqnximage QNX 8.0 x86_64 QEMU image builder
│   ├── run-qnx-vm.sh            # Rootless QEMU-KVM launcher with SLIRP hostfwd
│   ├── stop-qnx-vm.sh           # Clean VM shutdown
│   ├── deploy-qnx.sh            # qcc cross-compile + ETXTBSY-safe slay/rm/scp deploy
│   └── run_benchmarks.py        # Automated live QNX 8.0 Exp A/B/C + pure-SVG generator
├── docs/
│   ├── CODELAB.md               # Standalone QNX 8.0 developer tutorial (Best Codelab entry)
│   ├── assets/                  # Web Safety Workbench cockpit captures (dark nominal/fault & light)
│   └── benchmarks/              # Live QNX 8.0 results.json, summary.md, and 3 SVG charts
├── Makefile                     # Dual-arch qcc (x86_64 / aarch64le) + host C99 ASan/UBSan test target
└── LICENSE                      # MIT License
```

---

## Selected Literature References

- **Abdullah et al. (2024).** *Investigation of Brake Pad Wear Impact on AEB Pedestrian Performance on Wet Road.* IJAME, 21(2).
- **Abrar & Hariri (2023).** *Anomaly Behavior Analysis Framework for Securing Autonomous Vehicle Perception (Physics-Based).* arXiv:2308.05962.
- **Bansal, Yeghiazaryan & Khachatryan (2026).** *Synergistic Simplex: Cooperative Runtime Assurance for Safety-Critical Autonomous Systems.* arXiv:2605.08190.
- **Becker, Dasari & Casini (2023).** *On the QNX IPC: Assessing Predictability for Local and Distributed Real-Time Systems.* IEEE RTAS.
- **Chapman (2022).** *TRL PPR2017: AV In-Use Safety Monitoring — Minimum Dataset Specification.* TRL.
- **Cui, Wu & Yang (2026).** *CS-WAM: Conformal Safety-Shielded Latent World-Action Models for Real-Time OOD Autonomous Driving.* arXiv:2612.07204.
- **Deng, Zhang & Ding (2024).** *Interference-Free Operating System: 6 Years' Experience Mitigating Cross-Core Interference in Linux.* IEEE RTSS.
- **Donà, Rusciano & Trentadue (2026).** *Using Automated Vehicles Operational Data to Confirm Safety (UNECE ISMR).* arXiv:2602.07855.
- **Gao, Lu & Fu (2026).** *QEMU-Based Bus Simulation and Precise Timing Modeling Method.* Electronics, 15(5).
- **Ma, Wang & Zhao (2026).** *SlowPerception: Physical-World Latency Attack Against Camera-Based Perception.* ACM CCS.
- **Miller et al. (2023).** *RTAEval: A Framework for Evaluating Runtime Assurance Logic.* arXiv:2306.10110.
- **Molnar, Alan & Kiss (2022).** *Input-to-State Safety with Input Delay in Longitudinal Vehicle Control.* arXiv:2203.00148.
- **Phan, Grosu & Jansen (2019).** *Neural Simplex Architecture.* arXiv:1908.00528.
- **Shah (2026).** *Certifying the Black Box: Continuous Statistical Assurance for Autonomous Vehicles (UN GTR ISMR).* Zenodo.
- **Shojaei (2026).** *Conformal Recovery-Deadline Certificates for Runtime Assurance of Adapting Controllers.* arXiv:2606.25371.
- **Xu, Wu & Fan (2025).** *Enhanced Velocity-Adaptive Scheme: Joint Fair Access and AoI Optimization.* arXiv:2504.14242.
- **Zhao, Zhang & Sun (2026).** *Spatiotemporal-Aware Bit-Flip Injection on DNN-Based ADAS (STAFI).* arXiv:2604.03753.

---

## License

Released under the [MIT License](LICENSE). QNX SDP 8.0 binaries, licenses, and VM images are strictly excluded via `.gitignore` and must be provisioned separately by the user under QNX's non-commercial or commercial SDP license.
