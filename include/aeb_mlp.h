/*
 * QNX AEB-Guard: Pure C99 Deterministic Edge-AI MLP (6 -> 24 -> 12 -> 2) & O(1) OOD Z-Norm
 *
 * Shared single source of truth between:
 *  - QNX 8.0 isolated perception process (src/ai_perception.c)
 *  - Host C99 unit test suite (tests/test_aeb_safety.c)
 */

#ifndef AEB_MLP_H
#define AEB_MLP_H

#include <math.h>
#include "ai_weights.h"

static inline float aeb_mlp_clampf(float x, float lo, float hi) {
    if (isnan(x)) return lo;
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline float aeb_mlp_sigmoidf(float x) {
    if (isnan(x)) return 0.5f;
    if (x > 25.0f) return 1.0f;
    if (x < -25.0f) return 0.0f;
    return 1.0f / (1.0f + expf(-x));
}

static inline void aeb_mlp_build_features(float d_m, float v_ego, float v_lead,
                                          float mu_road, float eta_pad,
                                          float out_feats[AI_IN_DIM]) {
    float v_rel = v_ego - v_lead;
    float ttc = (v_rel > 0.2f) ? (d_m / v_rel) : 50.0f;
    float inv_ttc = aeb_mlp_clampf(1.0f / fmaxf(ttc, 0.15f), 0.0f, 6.67f);

    out_feats[0] = d_m;
    out_feats[1] = v_ego;
    out_feats[2] = v_rel;
    out_feats[3] = mu_road;
    out_feats[4] = eta_pad;
    out_feats[5] = inv_ttc;
}

/* Pure C99 deterministic MLP forward pass + constant-time OOD Z-norm (<5 us) */
static inline void aeb_mlp_infer(const float raw_in[AI_IN_DIM],
                                 float *out_risk, float *out_accel, float *out_ood) {
    float xn[AI_IN_DIM];
    float sq_sum = 0.0f;
    for (int i = 0; i < AI_IN_DIM; i++) {
        xn[i] = (raw_in[i] - AI_FEAT_MEAN[i]) / AI_FEAT_STD[i];
        sq_sum += xn[i] * xn[i];
    }
    /* Root-mean-square normalized distance from training distribution */
    *out_ood = sqrtf(sq_sum / (float)AI_IN_DIM);

    float h1[AI_H1_DIM];
    for (int j = 0; j < AI_H1_DIM; j++) {
        float acc = AI_B1[j];
        const float *wrow = &AI_W1[j * AI_IN_DIM];
        for (int i = 0; i < AI_IN_DIM; i++) acc += wrow[i] * xn[i];
        h1[j] = (acc > 0.0f) ? acc : 0.0f;
    }

    float h2[AI_H2_DIM];
    for (int j = 0; j < AI_H2_DIM; j++) {
        float acc = AI_B2[j];
        const float *wrow = &AI_W2[j * AI_H1_DIM];
        for (int i = 0; i < AI_H1_DIM; i++) acc += wrow[i] * h1[i];
        h2[j] = (acc > 0.0f) ? acc : 0.0f;
    }

    float z0 = AI_B3[0];
    float z1 = AI_B3[1];
    for (int i = 0; i < AI_H2_DIM; i++) {
        z0 += AI_W3[0 * AI_H2_DIM + i] * h2[i];
        z1 += AI_W3[1 * AI_H2_DIM + i] * h2[i];
    }

    *out_risk = aeb_mlp_sigmoidf(z0);
    *out_accel = tanhf(z1) * 10.0f;
}

#endif /* AEB_MLP_H */
