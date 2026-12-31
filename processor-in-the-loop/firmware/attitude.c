/* Portage C (float32) de control.Attitude.step pour le Skywalker X8 : voir attitude.h. */
#include "attitude.h"
#include <math.h>

#define DT 2.5e-3f
#define G_ACC 9.81f
#define RHO 1.225f
#define V_TRIM 18.0f
#define S_W 0.75f
#define B_W 2.1f
#define C_W 0.35714285714285715f
#define JX 1.229f
#define JY 0.1702f
#define JZ 0.8808f
#define JXZ 0.9343f
#define CLDA 0.12018814125782745f
#define CNDA (-0.00339f)
#define CMDE (-0.2292f)
#define TAU_SERVO 0.04f
#define DMAX 0.5235987755982988f
#define KANG 4.0f
#define WN 40.0f
#define ZETA 0.8f
/* gains du X8 (bande passante 15 rad/s) */
static const float KP[2] = {0.22f, 0.30f}, KQ[2] = {0.20f, 0.60f}, KR[2] = {0.0f, 0.0f}, KNU[3] = {15.0f, 15.0f, 0.0f};
#define SM_LAM 2.0f
#define SM_KS 10.0f
#define SM_PHI 0.2f

static inline float satf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void sof_step2(sof_t *f, float x)
{
    const float h = DT / 4.0f;
    for (int i = 0; i < 4; i++) {
        float ydd = WN * WN * (x - f->y) - 2.0f * ZETA * WN * f->yd;
        f->yd += h * ydd;
        f->y += h * f->yd;
    }
}

void att_init(att_t *a, int law, float trim_de)
{
    *a = (att_t){0};
    a->law = law;
    a->trim_de = trim_de;
    a->fu[1].y = trim_de;
    a->u_model[1] = a->u_cmd[1] = trim_de;
}

void att_step(att_t *a, const float in[ATT_N_IN], float u[3])
{
    const float phi = in[0], th = in[1], p = in[2], q = in[3], r = in[4], phi_c = in[5], th_c = in[6], qbar = in[8];
    float va = in[7] > 8.0f ? in[7] : 8.0f;
    float p_c = satf(KANG * (phi_c - phi), -1.5f, 1.5f);
    float q_c = satf(KANG * (th_c - th), -0.8f, 0.8f) + G_ACC / va * sinf(phi) * tanf(phi) * cosf(th);
    float r_c = G_ACC / va * sinf(phi) * cosf(th);
    if (a->law == ATT_PID) {
        const float q_ref = 0.5f * RHO * V_TRIM * V_TRIM;
        float s = satf(q_ref / (qbar > 50.0f ? qbar : 50.0f), 0.5f, 2.0f);
        float ep = p_c - p, eq = q_c - q, er = r_c - r;
        a->ip = satf(a->ip + ep * DT, -0.5f, 0.5f);
        a->iq = satf(a->iq + eq * DT, -0.5f, 0.5f);
        a->ir = satf(a->ir + er * DT, -0.5f, 0.5f);
        u[0] = satf(s * (KP[0] * ep + KP[1] * a->ip), -DMAX, DMAX);
        u[1] = satf(a->trim_de - s * (KQ[0] * eq + KQ[1] * a->iq), -DMAX, DMAX);
        u[2] = satf(-s * (KR[0] * er + KR[1] * a->ir), -DMAX, DMAX);
        return;
    }
    /* INDI : modèle d'actionneur du premier ordre piloté par la commande (servos sans retour de position) */
    const float am = DT / TAU_SERVO;
    for (int i = 0; i < 3; i++) a->u_model[i] += am * (a->u_cmd[i] - a->u_model[i]);
    const float w[3] = {p, q, r};
    float wf[3], wd[3], uf[3];
    for (int i = 0; i < 3; i++) { sof_step2(&a->fw[i], w[i]); wf[i] = a->fw[i].y; wd[i] = a->fw[i].yd; }
    for (int i = 0; i < 3; i++) { sof_step2(&a->fu[i], a->u_model[i]); uf[i] = a->fu[i].y; }
    float nu[3] = {KNU[0] * (p_c - wf[0]), KNU[1] * (q_c - wf[1]), KNU[2] * (r_c - wf[2])};
    float g = JX * JZ - JXZ * JXZ, g3 = JZ / g, g4 = JXZ / g;
    float sb = qbar * S_W * B_W, sc = qbar * S_W * C_W;
    float g11 = g3 * sb * CLDA + g4 * sb * CNDA;
    float g22 = sc * CMDE / JY;
    if (a->law == ATT_INDISM) {   /* terme glissant borné */
        float ew[2] = {p_c - wf[0], q_c - wf[1]};
        for (int i = 0; i < 2; i++) {
            a->ie[i] = satf(a->ie[i] + ew[i] * DT, -0.5f, 0.5f);
            float sig = ew[i] + SM_LAM * a->ie[i];
            nu[i] += SM_KS * satf(sig / SM_PHI, -1.0f, 1.0f);
        }
    }
    float dda = (nu[0] - wd[0]) / g11, dde = (nu[1] - wd[1]) / g22;
    a->u_cmd[0] = satf(uf[0] + dda, -DMAX, DMAX);
    a->u_cmd[1] = satf(uf[1] + dde, -DMAX, DMAX);
    a->u_cmd[2] = satf(uf[2], -DMAX, DMAX);
    for (int i = 0; i < 3; i++) u[i] = a->u_cmd[i];
}
