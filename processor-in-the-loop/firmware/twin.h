/* Agent jumeau A7 (détection de pannes silencieuses), portage C en simple précision du jumeau Python twin.py (X1-c).
 *
 * Même modèle nominal du Skywalker X8, mêmes filtres du second ordre, même calibration (Welford) et même test glissant
 * à confirmation que twin.Twin.step (variante de données air « full »). Aucune allocation dynamique, aucun double.
 */
#ifndef TWIN_H
#define TWIN_H

#include <stdint.h>

#define TWIN_N_IN 20      /* t, u, v, w, phi, theta, Va, p, q, r, ax, ay, az, da, de, dr, dt, wx, wy, wz */
#define TWIN_WIN 80       /* fenêtre roulis/tangage : 0,2 s à 400 Hz */
#define TWIN_WIN_FX 400   /* fenêtre longitudinale : 1 s */

enum { TWIN_NONE = 0, TWIN_ACT = 1, TWIN_MOTOR = 2 };

typedef struct { float y, yd; } sof_t;   /* filtre du second ordre (sortie et dérivée) */

typedef struct {
    float um[4], u0[4];                  /* modèle des servos et du moteur ; commandes de trim */
    sof_t fw[2], fp[3], fc[2], fa;       /* gyromètres, prédictions, part des commandes, accéléromètre longitudinal */
    float mean[3], var[3];
    uint32_t ncal;
    float zbuf[TWIN_WIN][3];
    float fxbuf[TWIN_WIN_FX];
    uint32_t nz, iz, nfx, ifx;
    float theta[2], pth[2];              /* efficacité estimée (moindres carrés récursifs) */
    float zmax[3], zwmax[3];
    uint32_t cnt;
    int alarm;
    float t_alarm;
    float l_est;                         /* position estimée de l'élevon gauche (dernier pas) */
} twin_t;

void twin_init(twin_t *s, float trim_de, float trim_dt);
/* Un pas (2,5 ms). in : 20 entrées ; z : résidus normalisés (NAN avant la fin de la calibration) ; r : résidus bruts.
 * Renvoie l'alarme verrouillée (TWIN_NONE, TWIN_ACT ou TWIN_MOTOR). */
int twin_step(twin_t *s, const float in[TWIN_N_IN], float z[3], float r[3]);

#endif
