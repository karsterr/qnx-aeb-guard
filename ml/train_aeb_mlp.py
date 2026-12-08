#!/usr/bin/env python3
"""
Train a compact, reproducible longitudinal AEB risk & comfort-braking MLP (6 -> 24 -> 12 -> 2)
using pure NumPy, evaluate on a held-out test split, and export deterministic C99 weights +
feature normalization statistics (for O(1) OOD Z-norm scoring) to include/ai_weights.h.
"""

from __future__ import annotations

import json
from pathlib import Path
import numpy as np

SEED = 42
N_TOTAL = 20000
GRAVITY = 9.80665


def generate_dataset(n: int, rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    """Generate physics-grounded longitudinal driving scenarios with realistic sensor noise."""
    v_ego = rng.uniform(0.0, 36.0, size=n)            # 0 .. 130 km/h
    v_lead = np.clip(v_ego + rng.normal(0.0, 10.0, size=n), 0.0, 38.0)
    # Include stopped-obstacle / cut-in scenarios (30%)
    stopped_mask = rng.random(n) < 0.30
    v_lead[stopped_mask] = 0.0

    d_m = rng.uniform(2.0, 95.0, size=n)
    # Bias 35% toward critical/warning headway range
    close_mask = rng.random(n) < 0.35
    d_m[close_mask] = rng.uniform(2.5, 30.0, size=close_mask.sum())

    mu_road = rng.choice([0.85, 0.70, 0.45, 0.30], size=n, p=[0.45, 0.20, 0.25, 0.10])
    mu_road = np.clip(mu_road + rng.normal(0.0, 0.03, size=n), 0.22, 0.92)
    eta_pad = np.clip(rng.uniform(0.50, 1.00, size=n), 0.45, 1.0)

    v_rel = v_ego - v_lead
    ttc = np.where(v_rel > 0.2, d_m / v_rel, 50.0)
    inv_ttc = np.clip(1.0 / np.maximum(ttc, 0.15), 0.0, 6.67)

    # Effective braking capacity & comfort-oriented teacher policy
    a_max = np.clip(mu_road * eta_pad * GRAVITY, 1.8, 9.5)
    v_sq_diff = np.maximum(0.0, v_ego**2 - v_lead**2)
    d_stop = v_ego * 0.25 + v_sq_diff / (2.0 * a_max)
    margin = d_m - 3.0 - d_stop

    # Smooth continuous risk score in [0, 1]
    risk = 1.0 / (1.0 + np.exp(0.32 * (margin - 3.5)))
    risk = np.clip(risk + 0.15 * np.clip(inv_ttc - 0.5, 0.0, 2.0) / 2.0, 0.0, 1.0)

    # Smooth predictive longitudinal acceleration target [m/s^2]
    # Comfort cruise/follow when margin is large; progressive braking as margin narrows
    target_v = np.minimum(28.0, v_lead + 2.0)
    cruise_acc = np.clip(0.35 * (target_v - v_ego), -1.5, 1.2)
    brake_need = -a_max * np.clip(1.0 - (margin / 18.0), 0.0, 1.0) ** 1.35
    accel = np.where(margin < 18.0, np.minimum(cruise_acc, brake_need), cruise_acc)
    accel = np.clip(accel, -a_max, 1.5)

    # Realistic sensor noise on observed features (targets remain ground-truth physics)
    X = np.column_stack([
        np.clip(d_m + rng.normal(0.0, 0.25, size=n), 0.5, 120.0),
        np.clip(v_ego + rng.normal(0.0, 0.12, size=n), 0.0, 42.0),
        v_rel + rng.normal(0.0, 0.15, size=n),
        np.clip(mu_road + rng.normal(0.0, 0.02, size=n), 0.18, 0.95),
        np.clip(eta_pad + rng.normal(0.0, 0.02, size=n), 0.40, 1.0),
        np.clip(inv_ttc + rng.normal(0.0, 0.03, size=n), 0.0, 7.0),
    ]).astype(np.float32)

    # Normalize accel target to [-1, 1] by dividing by 10.0 for balanced loss
    Y = np.column_stack([risk, accel / 10.0]).astype(np.float32)
    return X, Y


def relu(x: np.ndarray) -> np.ndarray:
    return np.maximum(0.0, x)


def sigmoid(x: np.ndarray) -> np.ndarray:
    return 1.0 / (1.0 + np.exp(-np.clip(x, -30.0, 30.0)))


def train_mlp(
    X_tr: np.ndarray,
    Y_tr: np.ndarray,
    X_val: np.ndarray,
    Y_val: np.ndarray,
    rng: np.random.Generator,
    epochs: int = 120,
    batch_size: int = 256,
    lr: float = 3e-3,
) -> dict[str, np.ndarray]:
    d_in, h1, h2, d_out = 6, 24, 12, 2
    W1 = (rng.normal(0, np.sqrt(2.0 / d_in), (d_in, h1))).astype(np.float32)
    b1 = np.zeros(h1, dtype=np.float32)
    W2 = (rng.normal(0, np.sqrt(2.0 / h1), (h1, h2))).astype(np.float32)
    b2 = np.zeros(h2, dtype=np.float32)
    W3 = (rng.normal(0, np.sqrt(2.0 / h2), (h2, d_out))).astype(np.float32)
    b3 = np.zeros(d_out, dtype=np.float32)

    params = {"W1": W1, "b1": b1, "W2": W2, "b2": b2, "W3": W3, "b3": b3}
    m = {k: np.zeros_like(v) for k, v in params.items()}
    v = {k: np.zeros_like(val) for k, val in params.items()}
    b1_a, b2_a, eps = 0.9, 0.999, 1e-8
    step = 0
    best_val = 1e9
    best_params = {k: val.copy() for k, val in params.items()}

    n = len(X_tr)
    for ep in range(1, epochs + 1):
        perm = rng.permutation(n)
        for s in range(0, n, batch_size):
            idx = perm[s : s + batch_size]
            xb, yb = X_tr[idx], Y_tr[idx]
            bs = len(xb)

            z1 = xb @ params["W1"] + params["b1"]
            a1 = relu(z1)
            z2 = a1 @ params["W2"] + params["b2"]
            a2 = relu(z2)
            z3 = a2 @ params["W3"] + params["b3"]

            out_risk = sigmoid(z3[:, 0:1])
            out_acc = np.tanh(z3[:, 1:2])
            pred = np.hstack([out_risk, out_acc])

            diff = (pred - yb) * (2.0 / bs)
            dz3_0 = diff[:, 0:1] * out_risk * (1.0 - out_risk)
            dz3_1 = diff[:, 1:2] * (1.0 - out_acc**2)
            dz3 = np.hstack([dz3_0, dz3_1])

            grads = {}
            grads["W3"] = a2.T @ dz3
            grads["b3"] = dz3.sum(axis=0)
            da2 = dz3 @ params["W3"].T
            dz2 = da2 * (z2 > 0)
            grads["W2"] = a1.T @ dz2
            grads["b2"] = dz2.sum(axis=0)
            da1 = dz2 @ params["W2"].T
            dz1 = da1 * (z1 > 0)
            grads["W1"] = xb.T @ dz1
            grads["b1"] = dz1.sum(axis=0)

            step += 1
            cur_lr = lr * (0.5 ** (ep // 50))
            for k in params:
                m[k] = b1_a * m[k] + (1.0 - b1_a) * grads[k]
                v[k] = b2_a * v[k] + (1.0 - b2_a) * (grads[k] ** 2)
                mh = m[k] / (1.0 - b1_a**step)
                vh = v[k] / (1.0 - b2_a**step)
                params[k] -= cur_lr * mh / (np.sqrt(vh) + eps)

        # Validation loss
        vp = forward(X_val, params)
        vloss = float(np.mean((vp - Y_val) ** 2))
        if vloss < best_val:
            best_val = vloss
            best_params = {k: val.copy() for k, val in params.items()}

    return best_params


def forward(X: np.ndarray, p: dict[str, np.ndarray]) -> np.ndarray:
    a1 = relu(X @ p["W1"] + p["b1"])
    a2 = relu(a1 @ p["W2"] + p["b2"])
    z3 = a2 @ p["W3"] + p["b3"]
    return np.hstack([sigmoid(z3[:, 0:1]), np.tanh(z3[:, 1:2])])


def fmt_arr(arr: np.ndarray) -> str:
    flat = arr.flatten().tolist()
    chunks = []
    for i in range(0, len(flat), 8):
        chunks.append("    " + ", ".join(f"{x:.6f}f" for x in flat[i : i + 8]))
    return ",\n".join(chunks)


def main() -> None:
    rng = np.random.default_rng(SEED)
    X, Y = generate_dataset(N_TOTAL, rng)
    X_tr, Y_tr = X[:16000], Y[:16000]
    X_val, Y_val = X[16000:18000], Y[16000:18000]
    X_te, Y_te = X[18000:], Y[18000:]

    mean = X_tr.mean(axis=0)
    std = np.maximum(X_tr.std(axis=0), 1e-5)

    X_tr_n = (X_tr - mean) / std
    X_val_n = (X_val - mean) / std
    X_te_n = (X_te - mean) / std

    params = train_mlp(X_tr_n, Y_tr, X_val_n, Y_val, rng)
    pred_te = forward(X_te_n, params)

    risk_mae = float(np.mean(np.abs(pred_te[:, 0] - Y_te[:, 0])))
    acc_mae = float(np.mean(np.abs(pred_te[:, 1] * 10.0 - Y_te[:, 1] * 10.0)))
    acc_r2 = float(
        1.0
        - np.sum((pred_te[:, 1] - Y_te[:, 1]) ** 2)
        / np.sum((Y_te[:, 1] - Y_te[:, 1].mean()) ** 2)
    )
    high_risk_true = Y_te[:, 0] >= 0.5
    high_risk_pred = pred_te[:, 0] >= 0.5
    tp = int(np.sum(high_risk_true & high_risk_pred))
    fp = int(np.sum(~high_risk_true & high_risk_pred))
    fn = int(np.sum(high_risk_true & ~high_risk_pred))
    f1 = (2.0 * tp) / max(2 * tp + fp + fn, 1)

    metrics = {
        "n_train": 16000,
        "n_val": 2000,
        "n_test": 2000,
        "architecture": "6-24-12-2 MLP (ReLU / Sigmoid+Tanh)",
        "test_risk_mae": round(risk_mae, 4),
        "test_risk_f1_at_0.5": round(f1, 4),
        "test_accel_mae_mps2": round(acc_mae, 4),
        "test_accel_r2": round(acc_r2, 4),
    }
    print("TEST METRICS:", json.dumps(metrics, indent=2))

    proj_dir = Path(__file__).resolve().parent.parent
    hdr_path = proj_dir / "include" / "ai_weights.h"
    metrics_path = proj_dir / "ml" / "training_metrics.json"
    metrics_path.write_text(json.dumps(metrics, indent=2) + "\n", encoding="utf-8")

    # Export transpose-friendly row-major weights [out][in] for clean C99 loops
    W1_t = params["W1"].T
    W2_t = params["W2"].T
    W3_t = params["W3"].T

    header = f"""/* Auto-generated by ml/train_aeb_mlp.py (seed={SEED}) — DO NOT EDIT BY HAND.
 * Architecture: 6 -> 24 (ReLU) -> 12 (ReLU) -> 2 (Sigmoid risk, Tanh*10 accel)
 * Held-out Test Metrics: risk_MAE={risk_mae:.4f}, risk_F1={f1:.4f}, accel_MAE={acc_mae:.4f} m/s^2, accel_R2={acc_r2:.4f}
 */
#ifndef AI_WEIGHTS_H
#define AI_WEIGHTS_H

#define AI_IN_DIM 6
#define AI_H1_DIM 24
#define AI_H2_DIM 12
#define AI_OUT_DIM 2

static const float AI_FEAT_MEAN[AI_IN_DIM] = {{
{fmt_arr(mean)}
}};

static const float AI_FEAT_STD[AI_IN_DIM] = {{
{fmt_arr(std)}
}};

static const float AI_W1[AI_H1_DIM * AI_IN_DIM] = {{
{fmt_arr(W1_t)}
}};

static const float AI_B1[AI_H1_DIM] = {{
{fmt_arr(params["b1"])}
}};

static const float AI_W2[AI_H2_DIM * AI_H1_DIM] = {{
{fmt_arr(W2_t)}
}};

static const float AI_B2[AI_H2_DIM] = {{
{fmt_arr(params["b2"])}
}};

static const float AI_W3[AI_OUT_DIM * AI_H2_DIM] = {{
{fmt_arr(W3_t)}
}};

static const float AI_B3[AI_OUT_DIM] = {{
{fmt_arr(params["b3"])}
}};

#endif /* AI_WEIGHTS_H */
"""
    hdr_path.write_text(header, encoding="utf-8")
    print(f"Wrote {hdr_path} ({hdr_path.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
