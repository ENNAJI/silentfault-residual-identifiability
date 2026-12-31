/* Couche matérielle minimale des cartes de validation (STM32L475 des st-iotnode, STM32F103 des nœuds M3 de FIT IoT-LAB). */
#ifndef BOARD_H
#define BOARD_H

#include <stdint.h>

#define REG(a) (*(volatile uint32_t *)(a))
#define DEMCR REG(0xE000EDFC)
#define DWT_CTRL REG(0xE0001000)
#define DWT_CYCCNT REG(0xE0001004)
#define SYST_CSR REG(0xE000E010)
#define SYST_RVR REG(0xE000E014)
#define SYST_CVR REG(0xE000E018)

void board_init(void);                /* horloge, liaison série par interruption, compteur de cycles */
const char *board_name(void);
uint32_t board_sysclk(void);
uint32_t board_baud(void);
void board_putc(uint8_t c);
void board_tx_flush(void);           /* attend la fin de l'émission en cours */
int board_rx_available(void);
uint8_t board_getc(void);             /* bloquant */
uint32_t board_rx_overrun(void);
void board_cache(int on);             /* cache et prélecture de la flash */
static inline uint32_t board_cycles(void) { return DWT_CYCCNT; }

#endif
