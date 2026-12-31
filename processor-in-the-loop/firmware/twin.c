/* Portage C (float32) du jumeau A7 : voir twin.h. Correspondance ligne à ligne avec twin.Twin.step (simulateur X1-c). */
#include "twin.h"
#include <math.h>

/* modèle nominal du Skywalker X8 (x8.py ; Gryte et al., ICUAS 2018) */
#define M_KG 3.364f
#define JX 1.229f
#define JY 0.1702f
#define JZ 0.8808f
#define JXZ 0.9343f
#define S_W 0.75f
#define B_W 2.1f
#define C_W 0.35714285714285715f
#define SPROP 0.10178760197630929f
#define KMOTOR 40.0f
#define CPROP 1.0f
#define RHO 1.225f
#define CL0 0.08673556671610734f
#define CLA 4.020328244000679f
#define CLQ 3.87f
#define CLDE 0.2780736201734713f
#define CD0 0.01970001181915082f
#define CDA1 0.07909146315766297f
#define CDA2 1.0554699867680841f
#define CDQ 0.0f
#define CDB1 (-0.005842980345415388f)
#define CDB2 0.14781193079241584f
#define CDDE 0.06334739678180232f
#define CM0 0.02275f
#define CMA (-0.4629f)
#define CMQ (-1.3012370370370372f)
#define CMDE (-0.2292f)
#define CY0 0.0f
#define CYB (-0.22387215700254048f)
#define CYP (-0.13735505263157893f)
#define CYR 0.08386876842105263f
#define CYDA 0.043276402502774876f
#define CL0R 0.0f
#define CLB (-0.08489628639662417f)
#define CLP (-0.40419799999999995f)
#define CLR 0.055520599999999996f
#define CLDA 0.12018814125782745f
#define CN0 0.0f
#define CNB 0.0283f
#define CNP 0.004365511578947368f
#define CNR (-0.07200000000000001f)
#define CNDA (-0.00339f)
#define G_ACC 9.81f
#define TAU_SERVO 0.04f
#define DMAX 0.5235987755982988f   /* 30° */

#define DT 2.5e-3f
#define T_CAL0 5.0f
#define T_CAL1 14.0f
#define THR_ATT 8.0f
#define THR_FX 30.0f
#define CONFIRM 20u
#define THETA_TAU 5.0f
#define WN 40.0f
#define ZETA 0.8f

static const float SIG_FLOOR[3] = {1.5f, 0.06f, 0.04f};

static float G1, G2, G3, G4, G5, G6, G7, G8;

static inline float satf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void sof_step(sof_t *f, float x)
{
    const float h = DT / 4.0f;
    for (int i = 0; i < 4; i++) {   /* 4 sous-pas pour la stabilité de l'intégration */
        float ydd = WN * WN * (x - f->y) - 2.0f * ZETA * WN * f->yd;
        f->yd += h * ydd;
        f->y += h * f->yd;
    }
}

static void mix_limit(float da, float de, float *da_s, float *de_s)
{
    float l = satf(de + da, -DMAX, DMAX), r = satf(de - da, -DMAX, DMAX);
    *da_s = 0.5f * (l - r);
    *de_s = 0.5f * (l + r);
}

/* efforts du modèle nominal ; xe : u, v, w, phi, theta, p, q, r, da, de, dt (indices de x8.py 3–7, 9–13, 15) */
typedef struct { float u, v, w, phi, th, p, q, r, da, de, dt; } xe_t;

static void forces_moments(const xe_t *x, const float wb[3], float *fx, float *l, float *m, float *n)
{
    float ur = x->u - wb[0], vr = x->v - wb[1], wr = x->w - wb[2];
    float va = sqrtf(ur * ur + vr * vr + wr * wr);
    if (va < 1e-5f) va = 1e-5f;
    float al = atan2f(wr, ur), be = asinf(satf(vr / va, -1.0f, 1.0f));
    float qs = 0.5f * RHO * va * va * S_W;
    float cq = C_W / (2.0f * va), bq = B_W / (2.0f * va);
    float lift = qs * (CL0 + CLA * al + CLQ * cq * x->q + CLDE * x->de);
    float drag = qs * (CD0 + CDA1 * al + CDA2 * al * al + CDB1 * be + CDB2 * be * be + CDQ * cq * x->q + CDDE * x->de * x->de);
    float fy_s = qs * (CY0 + CYB * be + CYP * bq * x->p + CYR * bq * x->r + CYDA * x->da);
    *l = qs * B_W * (CL0R + CLB * be + CLP * bq * x->p + CLR * bq * x->r + CLDA * x->da);
    *m = qs * C_W * (CM0 + CMA * al + CMQ * cq * x->q + CMDE * x->de);
    *n = qs * B_W * (CN0 + CNB * be + CNP * bq * x->p + CNR * bq * x->r + CNDA * x->da);
    float ca = cosf(al), sa = sinf(al), cb = cosf(be), sb = sinf(be);
    float s0 = -drag, s1 = fy_s, s2 = -lift;
    float f = ca * cb * s0 + ca * sb * s1 - sa * s2;
    float vd = va + x->dt * (KMOTOR - va);
    float thrust = 0.5f * RHO * SPROP * CPROP * vd * (vd - va);
    *fx = f - M_KG * G_ACC * sinf(x->th) + thrust;
}

/* accélérations angulaires p', q' du modèle (x8.deriv, composantes 9 et 10) et force spécifique longitudinale */
static void model(const xe_t *x, const float wb[3], float *pd, float *qd, float *sfx)
{
    float fx, l, m, n;
    forces_moments(x, wb, &fx, &l, &m, &n);
    *pd = G1 * x->p * x->q - G2 * x->q * x->r + G3 * l + G4 * n;
    *qd = G5 * x->p * x->r - G6 * (x->p * x->p - x->r * x->r) + m / JY;
    if (sfx) *sfx = (fx + M_KG * G_ACC * sinf(x->th)) / M_KG;
}

void twin_init(twin_t *s, float trim_de, float trim_dt)
{
    float g = JX * JZ - JXZ * JXZ;
    G1 = JXZ * (JX - JY + JZ) / g;
    G2 = (JZ * (JZ - JY) + JXZ * JXZ) / g;
    G3 = JZ / g;
    G4 = JXZ / g;
    G5 = (JZ - JX) / JY;
    G6 = JXZ / JY;
    G7 = ((JX - JY) * JX + JXZ * JXZ) / g;
    G8 = JX / g;
    *s = (twin_t){0};
    s->um[1] = s->u0[1] = trim_de;
    s->um[3] = s->u0[3] = trim_dt;
    s->theta[0] = s->theta[1] = 1.0f;
    s->pth[0] = s->pth[1] = 100.0f;
}

int twin_step(twin_t *s, const float in[TWIN_N_IN], float z[3], float r[3])
{
    const float t = in[0], u = in[1], v = in[2], w = in[3], phi = in[4], th = in[5], va_est = in[6];
    const float *gyro = &in[7], *acc = &in[10], *uc = &in[13], *wind = &in[17];
    z[0] = z[1] = z[2] = NAN;
    /* servos et moteur : premier ordre, discrétisation exacte */
    const float a = 1.0f - expf(-DT / TAU_SERVO);
    float da_s, de_s;
    mix_limit(uc[0], uc[1], &da_s, &de_s);
    const float ucmd[4] = {da_s, de_s, 0.0f, satf(uc[3], 0.0f, 1.0f)};
    for (int i = 0; i < 4; i++) s->um[i] += a * (ucmd[i] - s->um[i]);
    /* données air reconstruites : Pitot, incidence par l'accéléromètre normal, dérapage cinématique */
    float va_m = va_est > 8.0f ? va_est : 8.0f;
    float qs = 0.5f * RHO * va_m * va_m * S_W;
    float cl = -M_KG * acc[2] / qs;
    float al_h = (cl - CL0 - CLQ * C_W / (2.0f * va_m) * gyro[1] - CLDE * s->um[1]) / CLA;
    float rk0 = u - wind[0], rk1 = v - wind[1], rk2 = w - wind[2];
    float nrk = sqrtf(rk0 * rk0 + rk1 * rk1 + rk2 * rk2);
    float be_h = asinf(satf(rk1 / (nrk > 1.0f ? nrk : 1.0f), -1.0f, 1.0f));
    al_h = satf(al_h, -0.3f, 0.3f);
    be_h = satf(be_h, -0.3f, 0.3f);
    float rel0 = va_m * cosf(al_h) * cosf(be_h), rel1 = va_m * sinf(be_h), rel2 = va_m * sinf(al_h) * cosf(be_h);
    const float wb[3] = {u - rel0, v - rel1, w - rel2};
    xe_t xe = {u, v, w, phi, th, gyro[0], gyro[1], gyro[2], s->um[0], s->um[1], s->um[3]};
    float pd, qd, sfx, pd0, qd0;
    model(&xe, wb, &pd, &qd, &sfx);
    xe_t x0 = xe;
    x0.da = s->u0[0];
    x0.de = s->u0[1];
    model(&x0, wb, &pd0, &qd0, 0);
    /* filtres appariés */
    sof_step(&s->fw[0], gyro[0]);
    sof_step(&s->fw[1], gyro[1]);
    sof_step(&s->fa, acc[0]);
    const float meas[3] = {s->fw[0].yd, s->fw[1].yd, s->fa.y};
    sof_step(&s->fp[0], pd);
    sof_step(&s->fp[1], qd);
    sof_step(&s->fp[2], sfx);
    const float pred[3] = {s->fp[0].y, s->fp[1].y, s->fp[2].y};
    sof_step(&s->fc[0], pd - pd0);
    sof_step(&s->fc[1], qd - qd0);
    const float ctrl[2] = {s->fc[0].y, s->fc[1].y};
    for (int i = 0; i < 3; i++) r[i] = meas[i] - pred[i];
    /* recalage de l'efficacité (moindres carrés récursifs scalaires, garde d'excitation) */
    const float lam = 1.0f - DT / THETA_TAU;
    for (int i = 0; i < 2; i++) {
        float c = ctrl[i];
        if (fabsf(c) > 0.3f) {
            float y = meas[i] - (pred[i] - c);
            float kk = s->pth[i] * c / (lam + c * s->pth[i] * c);
            s->theta[i] = satf(s->theta[i] + kk * (y - s->theta[i] * c), 0.3f, 3.0f);
            s->pth[i] = (s->pth[i] - kk * c * s->pth[i]) / lam;
        }
    }
    /* calibration des résidus sans panne (Welford) */
    if (t >= T_CAL0 && t < T_CAL1) {
        s->ncal++;
        for (int i = 0; i < 3; i++) {
            float dlt = r[i] - s->mean[i];
            s->mean[i] += dlt / (float)s->ncal;
            s->var[i] += (dlt * (r[i] - s->mean[i]) - s->var[i]) / (float)s->ncal;
        }
        return s->alarm;
    }
    if (t < T_CAL1 || s->ncal < 10) return s->alarm;
    for (int i = 0; i < 3; i++) {
        float sd = sqrtf(s->var[i] + 1e-9f);
        z[i] = (r[i] - s->mean[i]) / (sd > SIG_FLOOR[i] ? sd : SIG_FLOOR[i]);
        float az = fabsf(z[i]);
        if (az > s->zmax[i]) s->zmax[i] = az;
    }
    /* moyennes glissantes : 0,2 s (roulis, tangage), 1 s (force longitudinale) */
    for (int i = 0; i < 3; i++) s->zbuf[s->iz][i] = z[i];
    s->iz = (s->iz + 1) % TWIN_WIN;
    if (s->nz < TWIN_WIN) s->nz++;
    s->fxbuf[s->ifx] = z[2];
    s->ifx = (s->ifx + 1) % TWIN_WIN_FX;
    if (s->nfx < TWIN_WIN_FX) s->nfx++;
    float zm[3] = {0.0f, 0.0f, 0.0f};
    for (uint32_t k = 0; k < s->nz; k++) { zm[0] += s->zbuf[k][0]; zm[1] += s->zbuf[k][1]; }
    zm[0] /= (float)s->nz;
    zm[1] /= (float)s->nz;
    for (uint32_t k = 0; k < s->nfx; k++) zm[2] += s->fxbuf[k];
    zm[2] /= (float)s->nfx;
    for (int i = 0; i < 3; i++) if (fabsf(zm[i]) > s->zwmax[i]) s->zwmax[i] = fabsf(zm[i]);
    /* suivi lent de la moyenne et de la variance, gelé dès qu'une alarme se prépare */
    const float track = 1.0f / (5.0f * 400.0f);
    float zatt = fabsf(zm[0]) > fabsf(zm[1]) ? fabsf(zm[0]) : fabsf(zm[1]);
    if (zatt < 0.5f * THR_ATT) {
        for (int i = 0; i < 2; i++) {
            s->mean[i] += (r[i] - s->mean[i]) * track;
            float d = r[i] - s->mean[i];
            s->var[i] += (d * d - s->var[i]) * track / 4.0f;
        }
    }
    if (fabsf(zm[2]) < 0.5f * THR_FX) s->mean[2] += (r[2] - s->mean[2]) * track;
    /* position réelle de l'élevon gauche déduite du résidu (pour l'isolation d'un blocage) */
    float qb = 0.5f * RHO * (va_est > 10.0f ? va_est : 10.0f) * (va_est > 10.0f ? va_est : 10.0f);
    float g11 = qb * S_W * B_W * (G3 * CLDA + G4 * CNDA);
    float g22 = qb * S_W * C_W * CMDE / JY;
    float vl0 = 0.5f * g11, vl1 = 0.5f * g22;
    s->l_est = s->um[1] + s->um[0] + (vl0 * (r[0] - s->mean[0]) + vl1 * (r[1] - s->mean[1])) / (vl0 * vl0 + vl1 * vl1);
    /* test à confirmation (50 ms), alarme verrouillée */
    if (s->alarm == TWIN_NONE && s->nz == TWIN_WIN) {
        int cls = zatt > THR_ATT ? TWIN_ACT : (zm[2] < -THR_FX ? TWIN_MOTOR : TWIN_NONE);
        s->cnt = cls ? s->cnt + 1 : 0;
        if (s->cnt >= CONFIRM) {
            s->alarm = cls;
            s->t_alarm = t;
        }
    }
    return s->alarm;
}
