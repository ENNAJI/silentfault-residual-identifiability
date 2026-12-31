/* Micrologiciel de validation sur carte (processor-in-the-loop) du jumeau A7 et de la loi d'attitude A1 — v2.
 *
 * Protocole (hôte -> nœud) : 0xA5 0x5A puis une commande ; nombres petit-boutistes.
 *   'I'                  informations (ligne ASCII « PIL ... »)
 *   'T'                  autotest du jumeau sur les vecteurs embarqués (ligne « AUTOTEST ... »)
 *   'R' + 2 f32          réinitialise le jumeau (trim de, dt) ; réponse 'r'
 *   'F' + 20 f32         un pas du jumeau ; réponse 20 octets : 5A A5, cycles u32, alarme u8, z 3 f32, somme u8
 *   'a' + u8 + f32       réinitialise la loi d'attitude (0 PID, 1 INDI, 2 INDI-SM ; trim de) ; réponse 'a'
 *   'G' + 9 f32          un pas de la loi d'attitude ; réponse 19 octets : 5A A5, cycles u32, u 3 f32, somme u8
 *   'K' + u8             cache et prélecture de la flash (1 marche, 0 arrêt) ; réponse 'k'
 *   'B' + u8 + u16       banc d'énergie de n secondes ; mode 0 : jumeau en continu ; 1 : loi INDI en continu ;
 *                        2 : veille (WFI, réveil SysTick 1 kHz) ; 3 : agent réel (un pas du jumeau toutes les 2,5 ms, WFI)
 *                        lignes « BENCH START » puis « BENCH END mode=.. pas=.. cycles_moy=.. occupation=.. »
 */
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <stdio.h>
#include "board.h"
#include "twin.h"
#include "attitude.h"
#include "vecteurs.h"

static twin_t tw;
static att_t att;
static volatile uint32_t ticks;

void SysTick_Handler(void) { ticks++; }

static void puts_(const char *s) { while (*s) board_putc((uint8_t)*s++); }
static void read_n(void *dst, uint32_t n) { uint8_t *p = dst; while (n--) *p++ = board_getc(); }

static void send_rec(uint8_t *out, int n)
{
    uint8_t ck = 0;
    for (int i = 0; i < n - 1; i++) ck += out[i];
    out[n - 1] = ck;
    for (int i = 0; i < n; i++) board_putc(out[i]);
}

static void cmd_autotest(void)
{
    twin_init(&tw, AUTOTEST_TRIM[0], AUTOTEST_TRIM[1]);
    float z[3], r[3], err = 0.0f;
    uint32_t cmax = 0, csum = 0, bad = 0;
    for (int k = 0; k < AUTOTEST_N; k++) {
        uint32_t c0 = board_cycles();
        twin_step(&tw, AUTOTEST_IN[k], z, r);
        uint32_t c = board_cycles() - c0;
        csum += c;
        if (c > cmax) cmax = c;
        for (int i = 0; i < 3; i++) {
            float e = fabsf(r[i] - AUTOTEST_R[k][i]) / (1.0f + fabsf(AUTOTEST_R[k][i]));
            if (e > err) err = e;
            if (e > 1e-3f) bad++;
        }
    }
    volatile float x = 0.5f;
    float m = fabsf(sinf(x) - 0.47942554f) + fabsf(cosf(x) - 0.87758256f) + fabsf(sqrtf(x) - 0.70710678f) + fabsf(expf(-x) - 0.60653066f)
              + fabsf(asinf(x) - 0.52359878f) + fabsf(atan2f(x, 1.0f) - 0.46364761f);
    char b[200];
    snprintf(b, sizeof b, "AUTOTEST %s n=%d hors_tol=%lu err_rel_max=%.3e libm_err=%.3e cycles_moy=%lu cycles_max=%lu\n",
             (bad == 0 && m < 1e-5f) ? "PASS" : "FAIL", AUTOTEST_N, (unsigned long)bad, (double)err, (double)m,
             (unsigned long)(csum / AUTOTEST_N), (unsigned long)cmax);
    puts_(b);
}

static void cmd_bench(uint8_t mode, uint16_t secs)
{
    const uint32_t f = board_sysclk();
    const uint32_t hz = (mode == 3) ? 400u : 1000u;
    SYST_RVR = f / hz - 1u;
    SYST_CVR = 0;
    SYST_CSR = 7u;   /* horloge processeur, interruption, marche */
    puts_("BENCH START\n");
    board_tx_flush();   /* ligne émise avant la veille */
    uint32_t end = (uint32_t)secs * hz, steps = 0, busy = 0;
    uint64_t csum = 0;
    float z[3], r[3], u[3];
    int k = 0;
    ticks = 0;
    twin_init(&tw, AUTOTEST_TRIM[0], AUTOTEST_TRIM[1]);
    att_init(&att, ATT_INDI, AUTOTEST_TRIM[0]);
    while (ticks < end) {
        if (mode == 0 || mode == 1) {
            uint32_t c0 = board_cycles();
            if (mode == 0) twin_step(&tw, AUTOTEST_IN[k], z, r);
            else { float in[ATT_N_IN] = {AUTOTEST_IN[k][4], AUTOTEST_IN[k][5], AUTOTEST_IN[k][7], AUTOTEST_IN[k][8], AUTOTEST_IN[k][9], 0.1f, 0.05f, AUTOTEST_IN[k][6], 0.5f * 1.225f * AUTOTEST_IN[k][6] * AUTOTEST_IN[k][6]}; att_step(&att, in, u); }
            csum += board_cycles() - c0;
            steps++;
            if (++k == AUTOTEST_N) { k = 0; twin_init(&tw, AUTOTEST_TRIM[0], AUTOTEST_TRIM[1]); }
        } else if (mode == 2) {
            __asm volatile("wfi");
        } else {   /* agent réel : un pas du jumeau par tic de 2,5 ms, veille le reste du temps */
            uint32_t t0 = ticks;
            uint32_t c0 = board_cycles();
            twin_step(&tw, AUTOTEST_IN[k], z, r);
            uint32_t c = board_cycles() - c0;
            csum += c;
            busy += c;
            steps++;
            if (++k == AUTOTEST_N) { k = 0; twin_init(&tw, AUTOTEST_TRIM[0], AUTOTEST_TRIM[1]); }
            while (ticks == t0) __asm volatile("wfi");
        }
    }
    SYST_CSR = 0;
    char b[200];
    double occ = (mode == 3) ? (double)busy / ((double)f * secs) : (mode == 2 ? 0.0 : 1.0);
    snprintf(b, sizeof b, "BENCH END mode=%u secondes=%u pas=%lu cycles_moy=%lu occupation=%.4f\n", mode, secs, (unsigned long)steps,
             (unsigned long)(steps ? csum / steps : 0), occ);
    puts_(b);
}

int main(void)
{
    board_init();
    twin_init(&tw, 0.0f, 0.0f);
    att_init(&att, ATT_PID, 0.0f);
    puts_("\nPIL ready\n");
    for (;;) {
        if (board_getc() != 0xA5) continue;
        if (board_getc() != 0x5A) continue;
        uint8_t cmd = board_getc();
        if (cmd == 'I') {
            char b[220];
            snprintf(b, sizeof b, "PIL fw 2.0 %s sysclk=%lu Hz baud=%lu sizeof(twin_t)=%u sizeof(att_t)=%u autotest_n=%d rx_overrun=%lu opt=%s\n",
                     board_name(), (unsigned long)board_sysclk(), (unsigned long)board_baud(), (unsigned)sizeof(twin_t),
                     (unsigned)sizeof(att_t), AUTOTEST_N, (unsigned long)board_rx_overrun(), PIL_OPT);
            puts_(b);
        } else if (cmd == 'T') {
            cmd_autotest();
        } else if (cmd == 'R') {
            float tr[2];
            read_n(tr, sizeof tr);
            twin_init(&tw, tr[0], tr[1]);
            board_putc('r');
        } else if (cmd == 'F') {
            float in[TWIN_N_IN], z[3], r[3];
            read_n(in, sizeof in);
            uint32_t c0 = board_cycles();
            int a = twin_step(&tw, in, z, r);
            uint32_t cyc = board_cycles() - c0;
            uint8_t out[20] = {0x5A, 0xA5};
            memcpy(&out[2], &cyc, 4);
            out[6] = (uint8_t)a;
            memcpy(&out[7], z, 12);
            send_rec(out, 20);
        } else if (cmd == 'a') {
            uint8_t law;
            float de;
            read_n(&law, 1);
            read_n(&de, 4);
            att_init(&att, law, de);
            board_putc('a');
        } else if (cmd == 'G') {
            float in[ATT_N_IN], u[3];
            read_n(in, sizeof in);
            uint32_t c0 = board_cycles();
            att_step(&att, in, u);
            uint32_t cyc = board_cycles() - c0;
            uint8_t out[19] = {0x5A, 0xA5};
            memcpy(&out[2], &cyc, 4);
            memcpy(&out[6], u, 12);
            send_rec(out, 19);
        } else if (cmd == 'K') {
            uint8_t on;
            read_n(&on, 1);
            board_cache(on);
            board_putc('k');
        } else if (cmd == 'B') {
            uint8_t mode;
            uint16_t secs;
            read_n(&mode, 1);
            read_n(&secs, 2);
            cmd_bench(mode, secs);
        }
    }
}
