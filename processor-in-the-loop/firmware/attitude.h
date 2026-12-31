/* Loi d'attitude de l'agent A1 (Skywalker X8) : boucle d'angle P et boucle de vitesse angulaire PID séquencé, INDI ou
 * INDI-SM. Portage C en simple précision de control.Attitude (simulateur X1-c), aile volante sans gouverne de direction.
 */
#ifndef ATTITUDE_H
#define ATTITUDE_H

#include "twin.h"   /* sof_t */

#define ATT_N_IN 9   /* phi, theta, p, q, r, phi_c, theta_c, Va, qbar */

enum { ATT_PID = 0, ATT_INDI = 1, ATT_INDISM = 2 };

typedef struct {
    int law;
    float trim_de;
    float ip, iq, ir;
    sof_t fw[3], fu[3];
    float u_model[3], u_cmd[3];
    float ie[2];
} att_t;

void att_init(att_t *a, int law, float trim_de);
void att_step(att_t *a, const float in[ATT_N_IN], float u[3]);

#endif
