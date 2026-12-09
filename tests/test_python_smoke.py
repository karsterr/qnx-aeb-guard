#!/usr/bin/env python3
"""
Zero-dependency Python smoke tests for QNX AEB-Guard CI:
  1. Validates dashboard/server.py live TCP bridge, HTTP API, SSE stream, and error handling
  2. Validates scripts/run_benchmarks.py pure-SVG generators against archived QNX 8.0 results
  3. Validates ml/training_metrics.json and docs/benchmarks/results.json invariants
"""

from __future__ import annotations

import http.server
import json
import socket
import sys
import threading
import time
import urllib.error
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "dashboard"))
sys.path.insert(0, str(ROOT / "scripts"))

import server as dash_server  # noqa: E402
import run_benchmarks as bench  # noqa: E402


SAMPLE_STATUS = {
    "tick": 1200,
    "mode": "SYNERGISTIC",
    "scenario": 1,
    "fsm": "AI_NOMINAL",
    "reason": "NONE",
    "fault": "NONE",
    "d_m": 42.5,
    "v_ego": 25.0,
    "v_lead": 24.0,
    "mu": 0.85,
    "eta_pad": 1.0,
    "a_max_eff": 8.34,
    "h_cbf": 36.2,
    "min_h_cbf": 2.5,
    "a_safe": 0.0,
    "a_applied": -0.15,
    "alpha": 1.0,
    "ai_pid": 4201,
    "ai_risk": 0.04,
    "ai_accel": -0.15,
    "ai_ood": 0.42,
    "ai_restarts": 0,
    "last_recovery_ms": 0.0,
    "aoi_ms": 4.2,
    "aoi_budget_ms": 24.0,
    "ipc_us": {"last": 3.2, "max": 14.9},
    "jitter_us": {"last": 4.1, "p50": 3.98, "p95": 21.73, "p99": 50.14, "max": 152.49},
    "rtaeval": {"ac_utilization_pct": 88.5, "max_jerk_mps3": 120.0, "collisions": 0},
    "ismr_events": 1,
}

SAMPLE_ISMR = {
    "tick": 1000,
    "prev": "FAILSAFE_OVERRIDE",
    "next": "AI_NOMINAL",
    "reason": "RECOVERY_COMPLETE",
    "d_m": 60.0,
    "v_mps": 25.0,
    "h_cbf": 50.0,
    "aoi_ms": 4.0,
    "jitter_us": 4.0,
    "ai_pid": 4201,
}


def start_mock_qnx_peers() -> tuple[int, int, threading.Event]:
    stop = threading.Event()

    telem_srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    telem_srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    telem_srv.bind(("127.0.0.1", 0))
    telem_srv.listen(4)
    telem_srv.settimeout(0.5)
    telem_port = telem_srv.getsockname()[1]

    ctrl_srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    ctrl_srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    ctrl_srv.bind(("127.0.0.1", 0))
    ctrl_srv.listen(4)
    ctrl_srv.settimeout(0.5)
    ctrl_port = ctrl_srv.getsockname()[1]

    def telem_loop() -> None:
        while not stop.is_set():
            try:
                cli, _ = telem_srv.accept()
            except socket.timeout:
                continue
            with cli:
                line = (json.dumps(SAMPLE_STATUS) + "\n").encode("utf-8")
                while not stop.is_set():
                    try:
                        cli.sendall(line)
                        time.sleep(0.05)
                    except OSError:
                        break
        telem_srv.close()

    def ctrl_loop() -> None:
        while not stop.is_set():
            try:
                cli, _ = ctrl_srv.accept()
            except socket.timeout:
                continue
            with cli:
                cmd = cli.recv(1024).decode("utf-8", "replace").strip()
                if cmd == "ISMR":
                    cli.sendall((json.dumps(SAMPLE_ISMR) + "\n").encode("utf-8"))
                else:
                    cli.sendall(json.dumps({"ok": True, "echo": cmd}).encode("utf-8") + b"\n")
        ctrl_srv.close()

    threading.Thread(target=telem_loop, daemon=True).start()
    threading.Thread(target=ctrl_loop, daemon=True).start()
    return telem_port, ctrl_port, stop


def test_dashboard_bridge_and_http() -> None:
    telem_port, ctrl_port, stop = start_mock_qnx_peers()
    bridge = dash_server.QNXBridge("127.0.0.1", telem_port, ctrl_port)
    srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), dash_server.make_handler(bridge))
    http_port = srv.server_address[1]
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()

    try:
        # Wait for bridge to receive first telemetry packet
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not bridge.latest:
            time.sleep(0.05)
        assert bridge.latest is not None, "QNXBridge did not receive telemetry"

        base = f"http://127.0.0.1:{http_port}"

        # 1. GET /
        with urllib.request.urlopen(f"{base}/", timeout=3) as r:
            body = r.read().decode("utf-8")
            assert r.status == 200
            assert "QNX AEB-Guard" in body

        # 2. GET /api/status
        with urllib.request.urlopen(f"{base}/api/status", timeout=3) as r:
            st = json.loads(r.read().decode("utf-8"))
            assert st["qnx_connected"] is True
            assert st["fsm"] == "AI_NOMINAL"

        # 3. GET /api/ismr and /api/ismr.jsonl
        with urllib.request.urlopen(f"{base}/api/ismr", timeout=3) as r:
            ismr = json.loads(r.read().decode("utf-8"))
            assert len(ismr["events"]) == 1
            assert ismr["events"][0]["reason"] == "RECOVERY_COMPLETE"

        with urllib.request.urlopen(f"{base}/api/ismr.jsonl", timeout=3) as r:
            ndjson = r.read().decode("utf-8").strip()
            assert json.loads(ndjson)["tick"] == 1000

        # 4. POST /api/cmd
        req = urllib.request.Request(
            f"{base}/api/cmd",
            data=json.dumps({"cmd": "FAULT CLEAR"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=3) as r:
            resp = json.loads(r.read().decode("utf-8"))
            assert resp["ok"] is True
            assert resp["echo"] == "FAULT CLEAR"

        # 5. GET /events (SSE)
        with urllib.request.urlopen(f"{base}/events", timeout=3) as r:
            first_line = r.readline().decode("utf-8").strip()
            assert first_line.startswith("data: ")
            ev = json.loads(first_line[6:])
            assert ev["tick"] == 1200

        print("  [PASS] dashboard server TCP bridge + REST + SSE + ISMR smoke test")
    finally:
        bridge._stop.set()
        stop.set()
        srv.shutdown()
        srv.server_close()


def test_benchmark_artifacts_and_svg_generators() -> None:
    results = json.loads((ROOT / "docs" / "benchmarks" / "results.json").read_text(encoding="utf-8"))
    assert results["experiment_a_rtaeval"]["LATCHING"]["collisions"] == 0
    assert results["experiment_a_rtaeval"]["SYNERGISTIC"]["collisions"] == 0
    assert results["experiment_a_rtaeval"]["SYNERGISTIC"]["ac_utilization_pct"] > results["experiment_a_rtaeval"]["LATCHING"]["ac_utilization_pct"]
    assert results["experiment_b_ffi"]["CPU_STRESS"]["deadline_misses_10ms"] == 0
    assert all(r["collisions"] == 0 for r in results["experiment_c_scenarios_faults"])

    # Verify SVG generators produce well-formed XML
    for name, svg_str in [
        ("rtaeval", bench.svg_rtaeval(results["experiment_a_rtaeval"])),
        ("jitter_ffi", bench.svg_jitter_ffi(results["experiment_b_ffi"])),
        ("scenarios", bench.svg_scenarios(results["experiment_c_scenarios_faults"])),
    ]:
        root = ET.fromstring(svg_str)
        assert root.tag.endswith("svg"), f"{name} root is not <svg>"

    ml_metrics = json.loads((ROOT / "ml" / "training_metrics.json").read_text(encoding="utf-8"))
    assert ml_metrics["test_risk_f1_at_0.5"] > 0.95
    assert ml_metrics["test_accel_r2"] > 0.95
    print("  [PASS] benchmark results.json + SVG XML + ml/training_metrics.json validation")


def main() -> None:
    print("Running QNX AEB-Guard Python smoke tests...")
    test_dashboard_bridge_and_http()
    test_benchmark_artifacts_and_svg_generators()
    print("All Python smoke tests passed.")


if __name__ == "__main__":
    main()
