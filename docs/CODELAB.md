# From Linux to QNX 8.0 on QEMU-KVM: Building a 100 Hz Real-Time Resource Manager, Synchronous IPC, and Simplex Safety Monitor

> **Hands-On Developer Codelab · QNX Global Hackathon 2026**
> **Estimated Time:** 35–45 minutes · **Difficulty:** Intermediate (Linux C/POSIX developers new to QNX 8.0)
> **Project:** [QNX AEB-Guard](../) — Deterministic Runtime Assurance for Edge-AI Autonomous Emergency Braking

---

## Overview & Learning Objectives

If you have built embedded or systems software on Linux, switching to the **QNX Neutrino 8.0** microkernel requires rewiring a few core instincts. On Linux, device drivers live in kernel space, IPC is usually asynchronous over sockets or pipes, and deterministic real-time scheduling requires patching the kernel (`PREEMPT_RT`). On QNX 8.0, **almost everything—drivers, filesystems, networking (`io-sock`), and safety monitors—runs as isolated, MMU-protected user-space processes** communicating over synchronous microkernel message passing.

In this hands-on codelab, you will build, cross-compile, deploy, and fault-inject **QNX AEB-Guard**, a 4-process real-time safety architecture running live inside a rootless QNX 8.0 QEMU-KVM virtual machine:

1. **`aeb_guard`** — A QNX Resource Manager exposing `/dev/aeb_guard` and `/dev/aeb_guard_ismr`, with an isolated **100 Hz (`SCHED_FIFO` prio 40)** Control Barrier Function (CBF) + 3-state Synergistic Simplex safety kernel, hardware-cycle jitter telemetry (`ClockCycles()`), `slog2` black-box logging, and `io-sock` TCP telemetry/control bridges.
2. **`ai_perception`** — An isolated **low-priority (`SCHED_RR` prio 8)** Edge-AI process running a deterministic pure-C99 `6 → 24 → 12 → 2` MLP (`include/ai_weights.h`) with $O(1)$ Out-of-Distribution (OOD) Z-norm scoring and live fault-injection hooks.
3. **`vehicle_sim`** — A closed-loop **100 Hz (`SCHED_FIFO` prio 25)** longitudinal vehicle dynamics simulator with three automotive hazard scenarios (Highway Cut-In, Wet Road + Worn Brake Pads, Urban Pedestrian Pop-Out).
4. **`watchdog_supervisor`** — A self-healing process supervisor using `waitpid()` + `posix_spawn()` + `ClockCycles()` to respawn a `SIGKILL`ed AI process in milliseconds while `aeb_guard` maintains braking authority.

### By the end of this codelab, you will be able to:
- Build and boot a **rootless QNX 8.0 x86_64 QEMU-KVM** target with SSH and TCP port forwarding—no `sudo`, no TAP bridges.
- Cross-compile C99/GNU11 binaries for QNX 8.0 with `qcc` and design alignment-safe, checksummed IPC structs.
- Write a multi-device **QNX Resource Manager** (`/dev/aeb_guard` & `/dev/aeb_guard_ismr`) while avoiding three classic QNX C pitfalls (`<sys/iofunc.h>` include order, stack-buffer `MsgReply` + `_RESMGR_NOREPLY`, and `ETXTBSY`).
- Isolate a **100 Hz `SCHED_FIFO` timer-pulse control loop** on a private microkernel channel and measure real loop jitter with `ClockCycles()`.
- Prove **ISO 26262 Freedom from Interference (FFI)** under CPU stress, latency attacks, numeric/hallucination bit-flips, and `SIGKILL` crashes, then reproduce the full automated benchmark suite.

### Prerequisites

| Requirement | Details |
| :--- | :--- |
| **Host OS** | Linux x86_64 (KVM recommended via `/dev/kvm`; software fallback supported) |
| **QNX SDP 8.0** | Installed at `~/qnx800` (free non-commercial QNX Everywhere license) |
| **QEMU** | `qemu-system-x86_64` installed on host (`sudo apt install qemu-system-x86` / `dnf install qemu-system-x86`) |
| **SSH Key** | An SSH keypair in `~/.ssh/` (e.g., `~/.ssh/id_ed25519` + `~/.ssh/id_ed25519.pub`) |
| **Python 3** | Python 3.10+ (stdlib only for the Web Cockpit; `numpy` only if retraining the MLP via `make ml`) |

---

### Mental Model Shift: Linux vs. QNX 8.0 Microkernel

Before touching a single line of code, keep this translation table handy. Nearly every surprise a Linux developer hits on QNX comes from assuming the left column when QNX behaves like the right column.

| Concept | Linux Mental Model | QNX 8.0 Microkernel Mental Model |
| :--- | :--- | :--- |
| **Kernel architecture** | Monolithic kernel (`vmlinuz`) containing drivers, filesystems, and TCP/IP stack. | Tiny microkernel (`procnto-smp-instr`) handling only threads, scheduling, signals, and synchronous IPC. |
| **Creating `/dev/my_dev`** | Write a kernel module (`.ko`), register `cdev`, risk kernel panic on null dereference. | Write a normal **user-space Resource Manager** calling `resmgr_attach()`. A crash only kills that process. |
| **Native IPC** | Asynchronous pipes, Unix domain sockets, or shared memory + `epoll`. | Synchronous **`MsgSend()` / `MsgReceive()` / `MsgReply()`** with kernel-enforced **priority inheritance** plus non-blocking fixed-size **Pulses**. |
| **Networking stack** | In-kernel TCP/IP (`net/ipv4`), sockets live in `libc`. | User-space `io-sock` resource manager; binaries must explicitly link **`-lsocket`**. |
| **Real-time scheduling** | Requires `PREEMPT_RT` kernel and `CAP_SYS_NICE` to reduce latency. | Native fully preemptible microkernel with **`SCHED_FIFO` / `SCHED_RR`** priority levels (strict priority preemption out of the box). |
| **High-res timestamps** | `clock_gettime(CLOCK_MONOTONIC)` or architecture-specific `rdtsc`. | Portable hardware cycle counter **`ClockCycles()`** scaled by **`SYSPAGE_ENTRY(qtime)->cycles_per_sec`**. |
| **System logging** | `syslog` / `journalctl` / `dmesg`. | Lock-free shared-memory **`slog2f()`** (`-lslog2`), inspected via **`slog2info`**. |
| **Process inspection** | `ps -efL`, `top`, `pkill -9`. | **`pidin`**, **`pidin -f 'abpeN'`**, **`slay -f -s KILL`**. |
| **Updating live binaries** | Linux permits unlinking or overwriting paths via atomic rename while running. | Overwriting a running executable returns **`ETXTBSY` ("Text file busy")**—always `slay` and `rm -f` first. |

### System Architecture at a Glance

```mermaid
flowchart LR
    subgraph QNX["QNX 8.0 Microkernel (QEMU-KVM x86_64)"]
        AI["ai_perception (SCHED_RR prio 8 · C99 MLP 6-24-12-2 + OOD)"]
        WD["watchdog_supervisor (waitpid + posix_spawn · ClockCycles)"]
        SIM["vehicle_sim (SCHED_FIFO prio 25 · 100 Hz 1D Physics)"]

        subgraph GUARD["aeb_guard (Resource Manager & Safety Kernel)"]
            RT["RT Thread (SCHED_FIFO prio 40 · Private Channel · 100 Hz Pulse · CBF/AoI/FSM)"]
            RM["Main Dispatch Thread (/dev/aeb_guard · /dev/aeb_guard_ismr · IPC 0x401..0x404)"]
            TCP["io-sock Threads (TCP :9000 20 Hz JSONL · TCP :9001 Control)"]
        end

        SLOG["slog2 Shared Memory (slog2info -b aeb_guard)"]

        AI -- "MsgSend 0x401 / MsgReply (state + h_cbf)" --> RM
        SIM -- "MsgSend 0x402 / MsgReply (applied_accel)" --> RM
        WD -- "waitpid / posix_spawn" --> AI
        WD -- "MsgSend 0x404 (recovery_ms)" --> RM
        RM <--> RT
        RT --> SLOG
    end

    subgraph HOST["Linux Host (Rootless QEMU SLIRP)"]
        DASH["dashboard/server.py (Python 3 Stdlib · SSE · :8080)"]
        BENCH["scripts/run_benchmarks.py (Experiments A / B / C)"]
    end

    TCP -- "SLIRP hostfwd :9000" --> DASH
    DASH -- "SLIRP hostfwd :9001" --> TCP
    BENCH <--> TCP
```

---

## Module 1: Building & Booting a Rootless QNX 8.0 QEMU-KVM Target

One of the biggest friction points when starting with QNX on Linux is VM networking. Tutorials that ask you to configure `br0`, `tap0`, and `iptables` break on university Wi-Fi, corporate laptops, and rootless CI containers. Here, we use **QEMU SLIRP user-mode networking** (`-netdev user,hostfwd=...`), which works with zero root privileges on the host.

### Step 1.1: Source the QNX SDP 8.0 Environment

Every build or image-generation command needs QNX's host/target environment variables (`QNX_HOST`, `QNX_TARGET`, `PATH`):

```bash
source ~/qnx800/qnxsdp-env.sh
which qcc mkqnximage
```

Expected output:
```text
/home/<user>/qnx800/host/linux/x86_64/usr/bin/qcc
/home/<user>/qnx800/host/linux/x86_64/usr/bin/mkqnximage
```

### Step 1.2: Generate the QNX 8.0 QEMU Image (`scripts/build-qnx-vm.sh`)

Inspect `scripts/build-qnx-vm.sh`. Under the hood, it invokes QNX's official `mkqnximage` tool to assemble an x86_64 Image File System (`ifs.bin`) and a persistent virtual disk (`disk-qemu.vmdk`) pre-seeded with your SSH public key:

```bash
mkqnximage --type=qemu --arch=x86_64 --cpu=2 --ram=1G --data-size=256 \
  --hostname=qnx-aeb-guard --ssh-ident="$PUBKEY" --noprompt --build=all --force
```

Run it from the project root:

```bash
cd /path/to/qnx-aeb-guard
./scripts/build-qnx-vm.sh ~/.ssh/id_ed25519.pub
```

When complete, `vm/output/` contains:
- `vm/output/ifs.bin` — Bootable QNX 8.0 kernel + initial filesystem image.
- `vm/output/disk-qemu.vmdk` — 256 MB writable target disk with `sshd`, `io-sock`, and your authorized key.

### Step 1.3: Boot Rootless QEMU-KVM (`scripts/run-qnx-vm.sh`)

Look closely at the QEMU invocation in `scripts/run-qnx-vm.sh`:

```bash
KVM_FLAGS=(-cpu max)
if [ -w /dev/kvm ]; then
  KVM_FLAGS=(--enable-kvm -cpu host)
fi

qemu-system-x86_64 \
  -smp 2 "${KVM_FLAGS[@]}" \
  -m 1G \
  -drive "file=$VM_DIR/disk-qemu.vmdk,if=ide,id=drv0" \
  -kernel "$VM_DIR/ifs.bin" \
  -netdev "user,id=net0,hostfwd=tcp:127.0.0.1:2222-:22,hostfwd=tcp:127.0.0.1:9000-:9000,hostfwd=tcp:127.0.0.1:9001-:9001" \
  -device virtio-net-pci,netdev=net0 \
  -object rng-random,filename=/dev/urandom,id=rng0 \
  -device virtio-rng-pci,rng=rng0 \
  -display none \
  -serial "file:$LOGFILE" \
  -pidfile "$PIDFILE" \
  -daemonize
```

Why each flag matters:
- **`--enable-kvm -cpu host`**: Hardware-accelerated virtualization so `ClockCycles()` reflects real host TSC cadence and 100 Hz timer interrupts run with microsecond-scale jitter. If `/dev/kvm` isn't writable, it gracefully falls back to `-cpu max`.
- **`hostfwd=tcp:127.0.0.1:2222-:22,...`**: Maps three QNX guest TCP ports strictly onto host `127.0.0.1`: SSH (`2222 → 22`), live 20 Hz telemetry (`9000 → 9000`), and fault-injection control (`9001 → 9001`).
- **`virtio-net-pci`**: High-throughput paravirtualized NIC supported natively by QNX 8.0's `io-sock` (`vtnet0`).
- **`virtio-rng-pci`**: **Crucial for fast boot!** Without a hardware RNG device, QNX's `random` service can stall `sshd` key generation during boot.

Launch the VM:

```bash
./scripts/run-qnx-vm.sh
```

Expected output:
```text
Started QNX 8.0 QEMU-KVM VM (PID 12345).
  SSH:       ssh -p 2222 qnxuser@127.0.0.1
  Telemetry: 127.0.0.1:9000
  Control:   127.0.0.1:9001
  Serial:    .../vm/output/qemu-serial.log
```

### Step 1.4: Verify QNX 8.0 Boot, `pidin`, and `io-sock`

Wait ~5 seconds for boot to complete (you can inspect `tail -f vm/output/qemu-serial.log`), then connect over SSH:

```bash
ssh -p 2222 -i ~/.ssh/id_ed25519 root@127.0.0.1 \
  'uname -a && echo "---" && pidin -f "abpeN" | head -n 15 && echo "---" && ifconfig'
```

What to look for in the output:
- `uname -a` reports `QNX qnx-aeb-guard 8.0.0 ... x86pc x86_64`.
- `pidin -f "abpeN"` lists running processes with their PID (`a`), TID (`b`), priority (`p`), state (`e`), and name (`N`)—you should see `procnto-smp-instr`, `slogger2`, `io-sock`, and `sshd`.
- `ifconfig` shows the `vtnet0` interface with a SLIRP DHCP lease (`10.0.2.15`).

> [!TIP]
> To cleanly shut down the QEMU VM at any time, run `./scripts/stop-qnx-vm.sh`.

---

## Module 2: Cross-Compiling C99/GNU11 for QNX 8.0 with `qcc`

QNX SDP 8.0 ships **`qcc`**, a compiler driver wrapping GCC/Clang with QNX sysroot paths and target-variant selection (`-V<arch>`).

### Step 2.1: Anatomy of `Makefile`

Open `Makefile` to see how all four QNX binaries are built with zero external C/C++ dependencies:

```makefile
QCC ?= qcc
ARCH ?= gcc_ntox86_64
CFLAGS := -V$(ARCH) -std=gnu11 -O2 -Wall -Wextra -Iinclude
LDFLAGS_COMMON := -lm
LDFLAGS_GUARD := -lm -lslog2 -lsocket

BUILD_DIR := build
BINS := $(BUILD_DIR)/aeb_guard $(BUILD_DIR)/ai_perception \
        $(BUILD_DIR)/vehicle_sim $(BUILD_DIR)/watchdog_supervisor
```

Key QNX compiler details:
- **`-Vgcc_ntox86_64`**: Targets 64-bit x86_64 QNX Neutrino. To target a Raspberry Pi 4 later, you simply override `make ARCH=gcc_ntoaarch64le`.
- **`-std=gnu11`**: Enables standard C11/C99 features plus POSIX/QNX extensions (`usleep`, `SIGEV_PULSE_INIT`, `CLOCK_MONOTONIC`).
- **`-lslog2 -lsocket`** on `aeb_guard`: Unlike Linux (where `socket()`, `bind()`, `recv()` are inside `libc`), QNX 8.0 places BSD sockets in **`libsocket`** (talking to `io-sock`) and structured logging in **`libslog2`**. Forgetting `-lsocket` produces undefined-reference linker errors for every socket call!

### Step 2.2: (Optional) Retrain the Edge-AI MLP & Compile

The pre-generated deterministic C99 neural network weights live in `include/ai_weights.h`, trained on 20,000 physics-grounded longitudinal AEB samples (16,000 train / 2,000 val / 2,000 test) using pure NumPy (`ml/train_aeb_mlp.py`). Its held-out test metrics (`ml/training_metrics.json`) are:

- **Architecture:** `6 → 24 (ReLU) → 12 (ReLU) → 2 (Sigmoid risk, Tanh×10 accel)`
- **Risk MAE / F1@0.5:** `0.0137` / `0.9845`
- **Braking Acceleration MAE / $R^2$:** `0.2405 m/s²` / `0.9824`

To optionally regenerate `include/ai_weights.h` and cross-compile all four QNX 8.0 binaries:

```bash
source ~/qnx800/qnxsdp-env.sh
# Optional: make ml
make clean && make
file build/aeb_guard build/ai_perception build/vehicle_sim build/watchdog_supervisor
```

Expected `file` output confirms x86_64 ELF binaries built for QNX:
```text
build/aeb_guard:           ELF 64-bit LSB executable, x86-64, version 1 (SYSV), dynamically linked, ...
```

### Step 2.3: Zero-Copy Deterministic IPC Structs (`include/aeb_proto.h`)

In QNX, `MsgSend()` copies raw bytes directly from the sender's buffer to the receiver's buffer inside the microkernel—no serialization library, no JSON parsing on the hot path, no heap allocations. Every message begins with a 16-bit `type` field (used by QNX's dispatch router) followed by `version` and a magic guard (`0x41454238u`, `"AEB8"`):

```c
/* Custom QNX MsgSend message types (above _IO_MAX = 0x1ff) */
#define AEB_MSG_AI_REPORT   0x401u
#define AEB_MSG_SIM_STATE   0x402u
#define AEB_MSG_FAULT_CMD   0x403u
#define AEB_MSG_SUPERVISOR  0x404u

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
```

> [!WARNING]
> ### QNX Pitfall #1: Struct Padding & `offsetof(..., crc32)` Checksums
>
> Two silent bugs routinely break checksummed IPC structs in C:
> 1. **Uninitialized padding bytes:** Even when you assign every named field of a struct, any compiler-inserted alignment hole between fields contains stack garbage—causing sender and receiver checksums to randomly mismatch! **Always call `memset(&msg, 0, sizeof(msg))` before filling fields.**
> 2. **Trailing padding & `sizeof(msg) - sizeof(uint32_t)`:** On 64-bit x86_64, a struct containing `uint64_t` has 8-byte alignment, so the compiler pads `sizeof(aeb_ai_report_msg_t)` up to a multiple of 8 bytes (here `44` payload+crc bytes → `48` bytes total with 4 trailing padding bytes!). Computing the checksum over `sizeof(msg) - sizeof(uint32_t)` would hash `44` bytes—including `crc32` itself or trailing padding—instead of the `40` bytes preceding `crc32`!
>
> **The bulletproof fix** (used in both `src/ai_perception.c` and `src/aeb_guard.c`):
> ```c
> memset(&msg, 0, sizeof(msg));
> /* ... populate all fields ... */
> msg.crc32 = aeb_checksum32(&msg, (uint32_t)offsetof(aeb_ai_report_msg_t, crc32));
> ```
> Pair naturally aligned field ordering (`uint16+uint16+uint32`, then `uint64`s, then 32-bit fields) with `memset(..., 0)` and `offsetof(..., crc32)`.

---

## Module 3: Writing a QNX 8.0 Resource Manager (`/dev/aeb_guard` & `/dev/aeb_guard_ismr`)

On QNX, a **Resource Manager** is a user-space daemon that registers one or more pathnames in the global namespace. When any shell command (`cat /dev/aeb_guard`) or process (`open("/dev/aeb_guard", O_RDWR)`) accesses that path, the microkernel routes POSIX I/O messages directly to your `dispatch_handler()`.

### Step 3.1: Avoid the Most Infamous QNX Header Bug

> [!CAUTION]
> ### QNX Pitfall #2: Header Inclusion Order (`<sys/iofunc.h>` MUST Precede `<sys/dispatch.h>`)
>
> Look at lines 30–35 of `src/aeb_guard.c`:
> ```c
> #include <sys/iofunc.h>
> #include <sys/dispatch.h>
> #include <sys/neutrino.h>
> #include <sys/resmgr.h>
> #include <sys/slog2.h>
> #include <sys/syspage.h>
> ```
> **Do NOT let an auto-formatter alphabetically sort `<sys/dispatch.h>` above `<sys/iofunc.h>`!**
>
> Why? Inside QNX SDP headers, `<sys/dispatch.h>` pulls in `<sys/resmgr.h>`, which defaults `RESMGR_OCB_T` and `RESMGR_HANDLE_T` to `void` if they have not been defined yet. `<sys/iofunc.h>` defines `RESMGR_OCB_T` to `iofunc_ocb_t` and `RESMGR_HANDLE_T` to `iofunc_attr_t`. If `<sys/dispatch.h>` is included first, your `io_read_handler(..., RESMGR_OCB_T *ocb)` callback gets `void *ocb`, breaking `ocb->attr` and `ocb->offset` at compile time (or causing subtle signature mismatches).

### Step 3.2: Registering Two Virtual Devices on One Dispatch Loop

In `main()` (`src/aeb_guard.c`, lines 836–885), `aeb_guard` mounts **both** `/dev/aeb_guard` (live JSON telemetry snapshot) and `/dev/aeb_guard_ismr` (UN GTR ISMR black-box event log in JSONL) onto a single `dispatch_t` by giving each device its own `iofunc_attr_t`:

```c
static iofunc_attr_t g_attr_status;
static iofunc_attr_t g_attr_ismr;

dispatch_t *dpp = dispatch_create();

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

resmgr_attach(dpp, &rattr, AEB_GUARD_DEV_PATH, _FTYPE_ANY, 0, &cfuncs, &ifuncs, &g_attr_status);
resmgr_attach(dpp, &rattr, AEB_ISMR_DEV_PATH,  _FTYPE_ANY, 0, &cfuncs, &ifuncs, &g_attr_ismr);

dispatch_context_t *ctp = dispatch_context_alloc(dpp);
while (g_running) {
    if ((ctp = dispatch_block(ctp)) == NULL) {
        if (errno == EINTR) continue;
        break;
    }
    dispatch_handler(ctp);
}
```

Inside `io_read_handler`, distinguishing which virtual file the caller opened is a single pointer comparison: `if (ocb->attr == &g_attr_ismr)`.

### Step 3.3: Implementing `io_read_handler` Safely

Look at `io_read_handler()` in `src/aeb_guard.c` (lines 510–532):

```c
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
```

> [!WARNING]
> ### QNX Pitfall #3: Stack Buffers + `_RESMGR_NPARTS(1)` vs. `MsgReply()` + `_RESMGR_NOREPLY`
>
> Many introductory QNX tutorials populate `SETIOV(ctp->iov, buf, nbytes)` and return `_RESMGR_NPARTS(1)`. **That ONLY works if `buf` outlives `io_read_handler` (e.g., static or heap memory)!**
>
> Because the dispatch framework calls `MsgReplyv()` *after* your handler returns, pointing `ctp->iov` at a stack-allocated `char buf[16384]` reads freed stack memory and silently sends corrupted bytes to the client.
>
> **Two rules to make `cat /dev/aeb_guard` rock-solid:**
> 1. Call **`MsgReply(ctp->rcvid, nbytes, buf + ocb->offset, (size_t)nbytes)`** *while `buf` is still live on the stack*, then return **`_RESMGR_NOREPLY`** so the framework does not double-reply.
> 2. **Always advance `ocb->offset` and check `if (ocb->offset >= len)` to return 0 bytes (`_RESMGR_NPARTS(0)`).** Standard POSIX `cat` loops calling `read()` until it receives `0` (EOF). Without this check, `cat /dev/aeb_guard` prints JSON forever!

Once deployed (Module 7), any shell tool on QNX can inspect your live safety kernel like a native kernel driver:
```bash
cat /dev/aeb_guard
cat /dev/aeb_guard_ismr
```

---

## Module 4: Deterministic 100 Hz Real-Time Control Loop (`SCHED_FIFO` + Timer Pulses + `ClockCycles()`)

A safety monitor must never wait behind someone running `cat /dev/aeb_guard_ismr` or a slow TCP dashboard client. Therefore, `aeb_guard` isolates its 100 Hz safety loop onto a **dedicated `SCHED_FIFO` priority 40 thread with its own private microkernel channel**.

### Step 4.1: Spawning an Explicit `SCHED_FIFO` Priority-40 Thread

In `main()` (`src/aeb_guard.c`, lines 816–828):

```c
pthread_attr_t rt_attr;
pthread_attr_init(&rt_attr);
pthread_attr_setinheritsched(&rt_attr, PTHREAD_EXPLICIT_SCHED);
pthread_attr_setschedpolicy(&rt_attr, SCHED_FIFO);
struct sched_param rt_sp;
memset(&rt_sp, 0, sizeof(rt_sp));
rt_sp.sched_priority = 40;
pthread_attr_setschedparam(&rt_attr, &rt_sp);
pthread_t rt_tid;
pthread_create(&rt_tid, &rt_attr, rt_control_thread, NULL);
```

> [!IMPORTANT]
> Always call **`pthread_attr_setinheritsched(&rt_attr, PTHREAD_EXPLICIT_SCHED)`**. POSIX defaults to `PTHREAD_INHERIT_SCHED`, which silently ignores your `SCHED_FIFO` policy and priority `40` and inherits the parent thread's default priority instead!

### Step 4.2: Private Channel + 100 Hz `CLOCK_MONOTONIC` Timer Pulses

Inside `rt_control_thread()` (`src/aeb_guard.c`, lines 388–432), we avoid `usleep()` drift by binding a periodic POSIX timer to a QNX **Pulse** delivered directly into a private channel (`_NTO_CHF_PRIVATE`):

```c
int chid = ChannelCreate(_NTO_CHF_PRIVATE);
int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);

struct sigevent ev;
SIGEV_PULSE_INIT(&ev, coid, 40, RT_PULSE_CODE, 0);
timer_t tid;
timer_create(CLOCK_MONOTONIC, &ev, &tid);

struct itimerspec its;
its.it_value.tv_sec = 0;
its.it_value.tv_nsec = LOOP_PERIOD_NS;    /* 10,000,000 ns = 10 ms (100 Hz) */
its.it_interval.tv_sec = 0;
its.it_interval.tv_nsec = LOOP_PERIOD_NS;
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
```

Why this pattern is idiomatic QNX real-time engineering:
- **`_NTO_CHF_PRIVATE`**: Only threads inside `aeb_guard` can attach to this channel; external processes cannot flood or block the 100 Hz timer loop.
- **`_NTO_SIDE_CHANNEL`**: Allocates the connection ID from QNX's high side-channel range so it never collides with POSIX file descriptors (`0, 1, 2, ...`).
- **`SIGEV_PULSE_INIT(..., 40, ...)`**: The timer pulse itself carries priority `40`, waking `rt_control_thread` immediately without signal-handler reentrancy hazards.

### Step 4.3: Measuring Real Loop Jitter via `ClockCycles()`

On every 10 ms pulse, `safety_step_locked()` measures the true hardware-cycle delta against `LOOP_PERIOD_US` (`10000.0` µs) using QNX's system page clock frequency (`g_ctx.cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec`):

```c
if (c->last_tick_cyc != 0) {
    double dt_us = ((double)(now_cyc - c->last_tick_cyc) * 1e6) / (double)c->cps;
    double jitter = fabs(dt_us - LOOP_PERIOD_US);
    c->last_jitter_us = jitter;
    if (jitter > c->max_jitter_us) c->max_jitter_us = jitter;
    c->jitter_ring[c->jitter_ring_idx] = jitter;
    c->jitter_ring_idx = (c->jitter_ring_idx + 1u) % JITTER_HIST_CAP;
    if (c->jitter_ring_len < JITTER_HIST_CAP) c->jitter_ring_len++;
}
c->last_tick_cyc = now_cyc;
```

Percentiles (`p50`, `p95`, `p99`) are computed on demand outside the RT thread (when formatting JSON) by sorting a copy of the 2048-entry ring buffer—keeping the 100 Hz critical path strictly $O(1)$.

### Step 4.4: Closed-Form Delay-Aware CBF, Velocity-Adaptive AoI, and 3-State Synergistic Simplex FSM

Instead of an iterative QP/MPC solver (which introduces tail-latency spikes), `safety_step_locked()` executes a **closed-form, $O(1)$, zero-allocation safety kernel** in four steps (`src/aeb_guard.c`, lines 247–385):

1. **Dynamic Road Adhesion ($\mu$) & Brake-Pad Efficiency ($\eta_{\text{pad}}$):**
   $$a_{\max,\text{eff}} = \operatorname{clamp}\!\left(\mu \cdot \eta_{\text{pad}} \cdot \frac{m_{\text{nom}}}{m_{\text{eff}}} \cdot g,\ 1.5,\ 9.8\right)$$
   On wet pavement with worn pads ($\mu=0.45,\ \eta_{\text{pad}}=0.55$), $a_{\max,\text{eff}}$ drops from $8.34\text{ m/s}^2$ to $2.43\text{ m/s}^2$—more than tripling stopping distance!

2. **Velocity-Adaptive Age-of-Information (AoI) Budget:**
   $$\text{AoI}_{\max}(v) = \operatorname{clamp}\!\left(\frac{0.60}{\max(v_{\text{ego}}, 1.0)} \times 1000,\ 15\text{ ms},\ 60\text{ ms}\right)$$
   At highway speed ($30\text{ m/s}$), a perception frame older than $20\text{ ms}$ violates the $0.60\text{ m}$ blind-travel bound and triggers `REASON_AOI_BREACH`.

3. **Closed-Form Asymmetric Delay-Aware 1D Control Barrier Function (RSS + Molnar et al., 2022):**
   Measured IPC staleness feeds directly into the barrier, and the stopping-distance bound explicitly models **asymmetric braking**—ego is constrained by worn pads ($a_{\max,\text{eff}} = \mu \cdot \eta_{\text{pad}} \cdot g$), whereas a healthy lead vehicle on the same road can brake up to $a_{\text{lead},\max} = \operatorname{clamp}(1.15\,\mu g,\ a_{\max,\text{eff}},\ 9.8)$:
   $$\tau_{\text{eff}} = 0.030 + \operatorname{clamp}(\text{AoI},\ 0,\ 0.25)$$
   $$d_{\text{stop}} = \max\!\left(0,\ v_{\text{ego}} \tau_{\text{eff}} + \frac{v_{\text{ego}}^2}{2\,a_{\max,\text{eff}}} - \frac{v_{\text{lead}}^2}{2\,a_{\text{lead},\max}}\right)$$
   $$h(d, v_{\text{ego}}, v_{\text{lead}}) = d - d_{\min} - d_{\text{stop}}$$
   *(Why asymmetric matters: a naive symmetric $(v_{\text{ego}}^2 - v_{\text{lead}}^2)/(2 a_{\max,\text{eff}})$ formula falsely assumes the lead vehicle also has worn brake pads—underestimating required wet-road headway by >40 m!)*  
   When $h \le 0$ (`H_CRIT_M`), full deterministic emergency braking $-a_{\max,\text{eff}}$ engages immediately; inside the warning band $0 < h < 6.0\text{ m}$ (`H_WARN_M`), the analytical Lie-derivative condition $\dot{h} + \gamma h \ge 0$ ($\gamma = 1.2$, including measured lead deceleration $\hat{a}_{\text{lead}}$) yields the exact minimum safe deceleration $a_{\text{safe}}$ without any iterative solver loop.

4. **TCB Verification & 3-State Synergistic Simplex FSM:**
   Before trusting any AI proposal, the Trusted Computing Base checks CRC32 (`ai_crc_bad`), numeric bounds / `isfinite()` (`REASON_BITFLIP_NUMERIC`), kinematic physics consistency (`(h < 6.0m && risk < 0.20 && accel > -0.5)` or `(ttc_kin < 2.5s && risk < 0.20 && accel > -1.0)` → `REASON_HALLUCINATION`), AoI freshness, and OOD Z-score (`> 3.5`).

```mermaid
stateDiagram-v2
    [*] --> FAILSAFE_OVERRIDE: Boot (no AI frame yet)

    AI_NOMINAL --> GUARDED_BLEND: h <= 6.0m OR transient AoI/OOD (<= 30ms)
    AI_NOMINAL --> FAILSAFE_OVERRIDE: CRC / NaN / Hallucination / h <= 0m

    GUARDED_BLEND --> FAILSAFE_OVERRIDE: h <= 0m OR transient > 30ms OR fault
    GUARDED_BLEND --> AI_NOMINAL: !latching && h > 8.0m && 200ms healthy && 50ms ramp

    FAILSAFE_OVERRIDE --> GUARDED_BLEND: !latching && h > 8.0m && 200ms healthy streak
    FAILSAFE_OVERRIDE --> FAILSAFE_OVERRIDE: Classical Latching Mode (--latching)
```

Notice the two anti-chattering safeguards:
- **2.0 m Hysteresis (`H_REENTER_M = H_WARN_M + 2.0f = 8.0 m`)** plus a **20-tick (`200 ms`) healthy streak** (`REENTER_HEALTHY_TICKS`) prevent rapid oscillation at the safety boundary.
- **5-tick (`50 ms`) linear ramp (`BLEND_RAMP_TICKS`)** smoothly returns control from $a_{\text{safe}}$ back to $a_{\text{AI}}$, minimizing braking jerk ($\text{m/s}^3$). Passing `--latching` (or sending `MODE LATCHING` on port `9001`) switches to Classical Latching Simplex so you can benchmark the exact RTAEval tradeoff in Module 8.

---

## Module 5: Synchronous Microkernel IPC (`MsgSend`/`MsgReceive`) & Process Isolation

In QNX, your Resource Manager can simultaneously serve standard POSIX file operations (`open`, `read`) **and** custom binary IPC messages on the exact same `/dev/aeb_guard` pathname!

### Step 5.1: Attaching Custom Message Types (`message_attach`)

POSIX I/O messages occupy message types `0x000..0x1ff` (`_IO_MAX`). Any message type above `_IO_MAX` is yours. In `src/aeb_guard.c` (lines 864–871), we attach our custom range `0x401..0x404`:

```c
message_attr_t mattr;
memset(&mattr, 0, sizeof(mattr));
mattr.nparts_max = 1;
mattr.msg_max_size = 2048;
if (message_attach(dpp, &mattr, AEB_MSG_AI_REPORT, AEB_MSG_SUPERVISOR,
                   ipc_msg_handler, NULL) == -1) {
    perror("message_attach");
    return EXIT_FAILURE;
}
```

On the client side (`src/ai_perception.c` and `src/vehicle_sim.c`), opening `/dev/aeb_guard` returns a file descriptor that *is* a QNX connection ID (`coid`). A single kernel call performs a bidirectional request-reply transaction:

```c
int fd = open(AEB_GUARD_DEV_PATH, O_RDWR);
/* ... populate aeb_ai_report_msg_t msg ... */
if (MsgSend(fd, &msg, sizeof(msg), &state, sizeof(state)) == -1) {
    /* handle error */
}
```

Look closely at what happens in one `MsgSend()` round-trip (`ipc_msg_handler`, lines 541–583 of `src/aeb_guard.c`):
1. `ai_perception` sends its `risk_score`, `accel_cmd`, `ood_zscore`, `ClockCycles()` timestamp, and `crc32`.
2. `aeb_guard` validates the magic and `offsetof(..., crc32)` checksum, measures one-way IPC latency via `ClockCycles() - m.timestamp_cyc`, updates shared state under `g_ctx.lock`, and calls `MsgReply(ctp->rcvid, EOK, &rep, sizeof(rep))`.
3. The reply carries the latest vehicle state **plus** `h_cbf_m` (Synergistic Simplex feedback) and any active fault-injection command back to `ai_perception`—zero extra round-trips!

### Step 5.2: Process Isolation & Priority Hierarchy (ISO 26262 FFI)

Every subsystem runs in its own MMU-protected address space with explicit real-time scheduling priorities:

| QNX Process | Thread / Role | Policy & Priority | Code Location |
| :--- | :--- | :--- | :--- |
| **`aeb_guard`** | `rt_control_thread` (100 Hz CBF + FSM) | **`SCHED_FIFO` prio 40** | `src/aeb_guard.c:816` |
| **`vehicle_sim`** | 100 Hz `clock_nanosleep(TIMER_ABSTIME)` plant | **`SCHED_FIFO` prio 25** | `src/vehicle_sim.c:120` |
| **`aeb_guard`** | Dispatch + `io-sock` TCP threads | Default (prio 10) | `src/aeb_guard.c:831` |
| **`watchdog_supervisor`** | `waitpid` + `posix_spawn` supervisor | Default (prio 10) | `src/watchdog_supervisor.c:54` |
| **`ai_perception`** | C99 `6→24→12→2` MLP + OOD inference | **`SCHED_RR` prio 8** | `src/ai_perception.c:100` |

### Step 5.3: Proving Freedom from Interference Under `CPU_STRESS`

In `src/ai_perception.c` (lines 148–150), when `FAULT CPU_STRESS` is active, the AI process intentionally hammers the CPU with heavy transcendental math (`burn_cpu_ms(220000)`—220,000 `sin()*cos()` iterations per loop) and drops its `usleep(9500)` yield.

Because `ai_perception` runs at **`SCHED_RR` prio 8** in a separate address space while `aeb_guard`'s safety loop runs at **`SCHED_FIFO` prio 40** on a private timer-pulse channel, the QNX microkernel **immediately preempts the runaway AI process** the microsecond every 10 ms pulse fires. On a non-real-time Linux box running default `CFS`, a CPU-bound neighbor competes for timeslices and induces multi-millisecond scheduling jitter; on QNX 8.0, `aeb_guard`'s 100 Hz cadence stays rock-steady (see `docs/benchmarks/summary.md` for live measured percentiles).

---

## Module 6: Watchdog Self-Healing (`posix_spawn`) & Structured Black-Box Logging (`slog2`)

What happens if the AI process doesn't just lag or hallucinate—what if it **segfaults or gets `SIGKILL`ed** mid-braking?

### Step 6.1: Millisecond Crash Recovery via `waitpid()` + `posix_spawn()`

Why does `src/watchdog_supervisor.c` use **`posix_spawn()`** instead of Linux's classic `fork()` + `exec()`? On QNX, `fork()` must duplicate address-space metadata and page-table mappings before `exec()` immediately throws them away. `posix_spawn()` is QNX's native, low-overhead process creation call—ideal for deterministic safety watchdogs.

Examine the supervisor's recovery path (`src/watchdog_supervisor.c`, lines 80–101):

```c
int status = 0;
pid_t w = waitpid(pid, &status, 0);
if (w == pid) {
    uint64_t t_death = ClockCycles();
    restarts++;
    pid_t new_pid = -1;
    if (posix_spawn(&new_pid, ai_path, NULL, NULL, child_argv, environ) == 0) {
        uint64_t t_back = ClockCycles();
        float rec_ms = (float)(((double)(t_back - t_death) * 1e3) / (double)cps);
        printf("[watchdog_supervisor] Respawned ai_perception (new_pid=%d, recovery=%.2f ms)\n",
               (int)new_pid, rec_ms);
        notify_guard((int32_t)pid, (int32_t)new_pid, restarts, rec_ms);
    }
}
```

Trace the full self-healing sequence when you trigger `FAULT KILL_AI`:
1. `aeb_guard` clears `ai_seen = false` and sends `SIGKILL` to `g_ctx.ai_pid`.
2. On the very next 10 ms tick, `aeb_guard` sees `aoi_breach == true` and holds **`FAILSAFE_OVERRIDE`**, continuing deterministic CBF braking with zero vehicle interruption.
3. `watchdog_supervisor` wakes from `waitpid()`, spawns a fresh `ai_perception` instance with a brand-new PID via `posix_spawn()`, measures `recovery_ms` via `ClockCycles()`, and sends `AEB_MSG_SUPERVISOR` (`0x404`) to `/dev/aeb_guard`.
4. `aeb_guard` logs `REASON_AI_DEAD` to its ISMR black box and increments `ai_restarts`.
5. Once the new AI process delivers 20 consecutive healthy frames (`200 ms`) with $h > 8.0\text{ m}$, `aeb_guard` smoothly ramps back through `GUARDED_BLEND` to `AI_NOMINAL` and logs `REASON_RECOVERY_COMPLETE`.

### Step 6.2: Dual-Sink UN GTR ISMR Black-Box Logging (`slog2` + `/dev/aeb_guard_ismr`)

Automotive regulations (UNECE ISMR / TRL PPR2017) require an immutable operational event trail for every safety intervention. In `src/aeb_guard.c`, every FSM state transition or AI crash calls `record_ismr_event()` (lines 191–215), which writes to **two** QNX-native sinks simultaneously:

1. **In-memory 128-entry ring buffer** exposed as JSONL via `/dev/aeb_guard_ismr` (and downloadable from the cockpit at `/api/ismr.jsonl`).
2. **QNX `slog2` lock-free shared-memory logger** registered in `main()`:

```c
slog2_buffer_set_config_t scfg;
memset(&scfg, 0, sizeof(scfg));
scfg.num_buffers = 1;
scfg.verbosity_level = SLOG2_INFO;
scfg.buffer_set_name = "aeb_guard";
scfg.buffer_config[0].buffer_name = "ismr";
scfg.buffer_config[0].num_pages = 8;
if (slog2_register(&scfg, &g_ctx.slog_buf, 0) != 0) g_ctx.slog_buf = NULL;
```

Every transition emits a structured record via `slog2f()`:

```c
slog2f(c->slog_buf, 100, SLOG2_NOTICE,
       "ISMR tick=%llu %s->%s reason=%s d=%.2f v=%.2f h=%.2f aoi=%.1fms jitter=%.1fus pid=%d",
       (unsigned long long)ev->tick, fsm_name(prev), fsm_name(next),
       reason_name(reason), ev->d_m, ev->v_mps, ev->h_cbf,
       ev->aoi_ms, ev->jitter_us, ev->ai_pid);
```

Inspect the live QNX kernel-level system log at any time via SSH:

```bash
ssh -p 2222 -i ~/.ssh/id_ed25519 root@127.0.0.1 'slog2info -b aeb_guard'
```

---

## Module 7: Deploying, Debugging & Avoiding Real QNX Pitfalls

Now let's deploy all four compiled binaries into the running QNX 8.0 QEMU-KVM target and connect the real-time Digital Cockpit.

### Step 7.1: Automated Deployment (`scripts/deploy-qnx.sh`)

> [!WARNING]
> ### QNX Pitfall #4: `ETXTBSY` ("Text file busy") When Overwriting Running Binaries
>
> On Linux, `scp` or `install` over an active binary often succeeds (or only requires unlinking first). On QNX 8.0, the kernel holds an active lock on mapped executable text segments—running `scp build/aeb_guard root@127.0.0.1:/tmp/` while `/tmp/aeb_guard` is running fails with:
> ```text
> scp: /tmp/aeb_guard: Text file busy
> ```
> **Fix:** Always terminate all four processes with `slay -f -s KILL` and remove the old files **before** `scp`, as automated in `scripts/deploy-qnx.sh`:
> ```bash
> ssh ... root@127.0.0.1 \
>   'slay -f -s KILL watchdog_supervisor ai_perception vehicle_sim aeb_guard 2>/dev/null || true; \
>    rm -f /tmp/aeb_guard /tmp/ai_perception /tmp/vehicle_sim /tmp/watchdog_supervisor'
> ```

Deploy and start all four processes (Scenario 1 = Highway Cut-In):

```bash
./scripts/deploy-qnx.sh 1
```

Expected `pidin -f 'abpeN'` verification output structure (exact PIDs vary per run):

```text
     pid tid prio STATE           name
  135178   1  10r RECEIVE         /tmp/aeb_guard           # Main Resource Manager dispatch
  135178   2  40f RECEIVE         /tmp/aeb_guard           # Isolated 100 Hz SCHED_FIFO RT loop
  135178   3  10r REPLY           /tmp/aeb_guard           # io-sock TCP :9000 telemetry thread
  135178   4  10r REPLY           /tmp/aeb_guard           # io-sock TCP :9001 control thread
  135180   1  10r WAITPAGE/WAIT   /tmp/watchdog_supervisor # waitpid() supervising ai_perception
  135181   1   8r NANOSLEEP/READY /tmp/ai_perception       # Isolated low-prio SCHED_RR MLP
  135182   1  25f NANOSLEEP       /tmp/vehicle_sim         # 100 Hz SCHED_FIFO physics simulator
```

Notice how `pidin -f 'abpeN'` immediately confirms every architectural claim in one glance (`f` = `SCHED_FIFO`, `r` = `SCHED_RR`):
- `aeb_guard` thread 2 is sitting at **`40f`** (`SCHED_FIFO` prio 40, `RECEIVE` on its private pulse channel).
- `vehicle_sim` is at **`25f`** (`SCHED_FIFO` prio 25).
- `ai_perception` is isolated at **`8r`** (`SCHED_RR` prio 8).

Now test your two QNX Resource Manager virtual devices directly over SSH:

```bash
ssh -p 2222 -i ~/.ssh/id_ed25519 root@127.0.0.1 'cat /dev/aeb_guard'
ssh -p 2222 -i ~/.ssh/id_ed25519 root@127.0.0.1 'cat /dev/aeb_guard_ismr | tail -n 5'
```

### Step 7.2: Understanding `io-sock` + Rootless SLIRP TCP Framing

> [!WARNING]
> ### QNX Pitfall #5: `SIGPIPE` Crashes & TCP Segmentation Across QEMU SLIRP + `io-sock`
>
> When bridging telemetry (`:9000`) and commands (`:9001`) out of QNX `io-sock` through QEMU's user-mode SLIRP NAT, two network bugs can bite you:
> 1. **Unhandled `SIGPIPE` kills your safety daemon:** If a browser or Python bridge disconnects mid-stream while `tcp_telem_thread` calls `send()`, POSIX raises `SIGPIPE`, which terminates the *entire* `aeb_guard` process by default! Always set **`signal(SIGPIPE, SIG_IGN)`** in `main()` **and** pass **`MSG_NOSIGNAL`** to `send()` (`src/aeb_guard.c:673,770,786`).
> 2. **TCP is a byte stream, not a message protocol:** Across SLIRP, a single 16 KB `ISMR` response from `tcp_ctrl_thread` (or a burst of 20 Hz telemetry lines) can arrive split across multiple `recv()` calls—or coalesced into one.
>    - On `:9000` (streaming), `dashboard/server.py` accumulates into `buf` and splits strictly on `b"\n"`.
>    - On `:9001` (request-response), `aeb_guard` closes the client socket immediately after `send()` (`src/aeb_guard.c:770-772`), so reading in a loop until EOF (`if not data: break`) guarantees you never truncate a multi-segment `ISMR` dump.

### Step 7.3: Launch the Zero-Dependency Digital Cockpit & Inject Live Faults

Start the host cockpit server (pure Python 3 stdlib—no `pip install` needed):

```bash
python3 dashboard/server.py
```

Expected output:
```text
[dashboard] QNX AEB-Guard Cockpit live at http://127.0.0.1:8080 (QNX io-sock -> 127.0.0.1:9000/9001)
```

Open **`http://127.0.0.1:8080`** in your browser to watch the live 20 Hz SSE-driven ADAS HUD, CBF safety envelope, loop jitter, and FSM transitions.

You can also drive every endpoint and fault mode straight from the terminal:

```bash
# 1. Read live JSON status from QNX via the host bridge
curl -s http://127.0.0.1:8080/api/status | python3 -m json.tool

# 2. Switch to Scenario 2: Wet Road (mu=0.45) + Worn Brake Pads (eta=0.55)
curl -s -X POST http://127.0.0.1:8080/api/cmd -d '{"cmd":"SCENARIO 2"}'

# 3. Inject SlowPerception latency attack (+210 ms stall -> Velocity-Adaptive AoI shield)
curl -s -X POST http://127.0.0.1:8080/api/cmd -d '{"cmd":"FAULT SLOW_PERCEPTION"}'

# 4. Inject DRAM Bit-Flip / Overconfident Hallucination (NaN + risk=0.01)
curl -s -X POST http://127.0.0.1:8080/api/cmd -d '{"cmd":"FAULT BITFLIP"}'

# 5. SIGKILL the AI process and watch watchdog_supervisor respawn a new PID!
curl -s -X POST http://127.0.0.1:8080/api/cmd -d '{"cmd":"FAULT KILL_AI"}'

# 6. Clear fault & export the UN GTR ISMR black-box audit log
curl -s -X POST http://127.0.0.1:8080/api/cmd -d '{"cmd":"FAULT CLEAR"}'
curl -s http://127.0.0.1:8080/api/ismr.jsonl | tail -n 8
```

Check `watchdog_supervisor`'s live respawn log inside QNX:
```bash
ssh -p 2222 -i ~/.ssh/id_ed25519 root@127.0.0.1 'cat /tmp/supervisor.log'
```

---

## Module 8: Running the Automated Live QNX 8.0 Benchmark Suite

A great safety architecture shouldn't rely on anecdotes—it should produce reproducible, live-target evidence. Once your QNX 8.0 VM and the 4 processes are running (`./scripts/deploy-qnx.sh 1`), run the automated benchmark runner against the live QNX `io-sock` endpoints:

```bash
python3 scripts/run_benchmarks.py
```

### What the 3 Reproducible Experiments Measure

| Experiment | What It Tests on Live QNX 8.0 | Key Metrics Recorded |
| :--- | :--- | :--- |
| **Experiment A — RTAEval Simplex Comparison** | Runs identical scenarios under **`MODE LATCHING`** (Classical Latching Simplex) vs. **`MODE SYNERGISTIC`** (3-State Reverse-Switching Simplex with hysteresis + 50 ms ramp). | Safety Violation Rate (collisions), **AC Utilization %** (how much time the AI remains safely in control), and **Intervention Smoothness** (max jerk in $\text{m/s}^3$). |
| **Experiment B — ISO 26262 FFI Jitter & IPC** | Compares nominal operation vs. **`FAULT CPU_STRESS`** (`ai_perception` burning CPU at `SCHED_RR` prio 8 while `aeb_guard` runs at `SCHED_FIFO` prio 40). | 100 Hz loop jitter percentiles (**`p50`, `p95`, `p99`, `max` µs** via `ClockCycles()`) and synchronous `MsgSend` IPC latency (µs). |
| **Experiment C — 3 Scenarios × 4 Live Fault Matrix** | Exercises Highway Cut-In (100 km/h), Wet + Worn Pads ($\mu=0.45,\ \eta=0.55$), and Urban Pedestrian Pop-Out (50 km/h) across `CPU_STRESS`, `SLOW_PERCEPTION`, `BITFLIP_HALLUCINATION`, and `SIGKILL_AI`. | Minimum CBF barrier margin $h_{\min}$, collision count, FSM reason codes (`AOI_BREACH`, `BITFLIP_NUMERIC`, `HALLUCINATION`, `AI_DEAD`, `RECOVERY_COMPLETE`), `watchdog_supervisor` respawn time (`recovery_ms`), and ISMR event log completeness. |

### Where Results Are Saved

All verified live measurements, raw JSON/CSV captures, and generated figures are written under `docs/benchmarks/`, with the primary human-readable report at:

- **`docs/benchmarks/summary.md`** — Live measured tables from your QNX 8.0 QEMU-KVM target (always check this file for exact hardware-dependent numbers rather than assuming fixed values across different host CPUs).

---

## Exercises & Next Steps

Ready to take QNX AEB-Guard beyond this codelab? Try these four hands-on extensions:

1. **Add QNX Adaptive Partitioning (`aps`) CPU Budgets:**
   While `SCHED_FIFO` priority preemption guarantees `aeb_guard` wins CPU contention, QNX's **Adaptive Partitioning Scheduler (`aps`)** adds hard minimum CPU percentage guarantees across partitions while still letting unused cycles flow dynamically to lower-priority workloads. Create `safety_part` (60%) and `ai_part` (40%) with `aps create` and re-run Experiment B!
2. **Add a Writable Control Interface (`io_write_handler`) to `/dev/aeb_guard`:**
   Right now, fault commands enter over TCP port `9001`. Wire `ifuncs.write = io_write_handler;` in `src/aeb_guard.c` so QNX operators can inject faults directly from the shell with:
   ```bash
   echo "FAULT BITFLIP" > /dev/aeb_guard
   ```
   *(Hint: Call `iofunc_write_verify()`, read the payload from `ctp->msg + sizeof(msg->i)`, and reuse the existing command parser!)*
3. **Cross-Compile for ARM64 / Raspberry Pi 4 (QNX 8.0 Quick Start):**
   Our codebase uses zero x86-specific intrinsics—`ClockCycles()`, `SYSPAGE_ENTRY(qtime)`, `resmgr_attach()`, and pure C99 math compile cleanly for AArch64:
   ```bash
   make clean && make ARCH=gcc_ntoaarch64le
   ```
   Deploy to a Raspberry Pi 4 running QNX 8.0 and compare real bare-metal ARM64 `ClockCycles()` jitter against QEMU-KVM.
4. **Bridge a Live CAN / vCAN Sensor Bus:**
   Replace `vehicle_sim`'s internal physics loop with a Linux SocketCAN (`vcan0`) or CAN-over-UDP bridge feeding real radar headway (`d_m`) and wheel-speed (`v_ego`) frames into `AEB_MSG_SIM_STATE`.

---

## Troubleshooting Quick Reference

| Symptom | Root Cause | Solution |
| :--- | :--- | :--- |
| `qcc: command not found` | QNX SDP 8.0 env not sourced | Run `source ~/qnx800/qnxsdp-env.sh` in your current shell. |
| `undefined reference to socket` / `slog2f` | Missing QNX libraries | Link with `-lsocket -lslog2` (see `LDFLAGS_GUARD` in `Makefile`). |
| Compiler error on `ocb->attr` or `ocb->offset` | Wrong header order (Pitfall #2) | Ensure `#include <sys/iofunc.h>` appears **before** `#include <sys/dispatch.h>`. |
| `cat /dev/aeb_guard` hangs or prints garbage | Stack IOV or missing EOF (Pitfall #3) | Use `MsgReply(...)` + `return _RESMGR_NOREPLY;` and handle `if (ocb->offset >= len)` EOF. |
| `scp: /tmp/aeb_guard: Text file busy` | QNX `ETXTBSY` lock (Pitfall #4) | Run `slay -f -s KILL ... && rm -f /tmp/...` before `scp` (or use `./scripts/deploy-qnx.sh`). |
| SSH to port `2222` hangs during boot | Missing entropy or VM still booting | Verify `-device virtio-rng-pci` is present in `scripts/run-qnx-vm.sh` and inspect `vm/output/qemu-serial.log`. |
| Dashboard shows `qnx_connected: false` | `aeb_guard` not running or port conflict | Run `pidin -f 'abpeN' \| grep aeb_guard` inside QNX and check `/tmp/aeb_guard.log`. |

---

## Technical References

- **Delay-Aware Control Barrier Functions:** Molnar, Alan & Kiss (2022), *Input-to-State Safety with Input Delay in Longitudinal Vehicle Control* (arXiv:2203.00148).
- **Runtime Assurance & RTAEval Framework:** Miller et al. (2023), *RTAEval: A Framework for Evaluating Runtime Assurance Logic* (arXiv:2306.10110); Nigam & Talcott (2023), *Automating Recoverability Proofs for CPS with Runtime Assurance* (arXiv:2308.05749).
- **Velocity-Adaptive Age-of-Information (AoI) & Latency Attacks:** Xu, Wu & Fan (2025), *Enhanced Velocity-Adaptive Scheme: Joint Fair Access and AoI Optimization* (arXiv:2504.14242); Ma et al. (2026), *SlowPerception*.
- **Brake-Pad Degradation & Road Adhesion in AEB:** Abdullah et al. (2024); Santini et al. (2021); Li & Qiu (2025).
- **In-Service Monitoring & Reporting (ISMR):** Donà, Rusciano & Trentadue (2026), *Using Automated Vehicles Operational Data to Confirm Safety (UNECE ISMR)*; Chapman (2022), *TRL PPR2017 Minimum Dataset Specification*.
- **QNX Neutrino 8.0 Documentation:** QNX Software Development Platform 8.0 — *Writing a Resource Manager*, *Neutrino Microkernel Architecture*, `io-sock`, and `slog2`.
