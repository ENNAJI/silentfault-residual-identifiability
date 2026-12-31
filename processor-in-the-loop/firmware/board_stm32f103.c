/* IoT-LAB M3 (STM32F103REY, Cortex-M3 sans FPU) : 72 MHz (PLL sur HSE 16 MHz / 2 × 9 ; secours HSI 8 MHz / 2 × 16 = 64 MHz),
 * USART1 PA9/PA10, 500 000 bauds (débit de la liaison série des nœuds M3 sur FIT IoT-LAB). */
#include "board.h"

#define RCC_CR REG(0x40021000)
#define RCC_CFGR REG(0x40021004)
#define RCC_APB2ENR REG(0x40021018)
#define FLASH_ACR REG(0x40022000)
#define GPIOA_CRH REG(0x40010804)
#define USART1_SR REG(0x40013800)
#define USART1_DR REG(0x40013804)
#define USART1_BRR REG(0x40013808)
#define USART1_CR1 REG(0x4001380C)

#define RXBUF 4096u
static volatile uint8_t rxbuf[RXBUF];
static volatile uint32_t rx_head, rx_tail, rx_ovr;
static uint32_t sysclk = 8000000u;

const char *board_name(void) { return "STM32F103 Cortex-M3 no FPU (iotlab-m3)"; }
uint32_t board_sysclk(void) { return sysclk; }
uint32_t board_baud(void) { return 500000u; }
uint32_t board_rx_overrun(void) { return rx_ovr; }

void board_cache(int on)
{
    if (on) FLASH_ACR |= 1u << 4; else FLASH_ACR &= ~(1u << 4);   /* tampon de prélecture (pas de cache sur F1) */
}

void USART1_IRQHandler(void)
{
    uint32_t sr = USART1_SR;
    if (sr & (1u << 3)) rx_ovr++;
    if (sr & ((1u << 5) | (1u << 3))) {
        uint8_t c = (uint8_t)USART1_DR;   /* la lecture de DR après SR efface aussi le débordement */
        uint32_t h = rx_head, n = (h + 1u) % RXBUF;
        if (n != rx_tail) { rxbuf[h] = c; rx_head = n; } else rx_ovr++;
    }
}

int board_rx_available(void) { return rx_head != rx_tail; }

uint8_t board_getc(void)
{
    while (rx_tail == rx_head) {}
    uint8_t c = rxbuf[rx_tail];
    rx_tail = (rx_tail + 1u) % RXBUF;
    return c;
}

void board_putc(uint8_t c)
{
    while (!(USART1_SR & (1u << 7))) {}
    USART1_DR = c;
}

void board_tx_flush(void) { while (!(USART1_SR & (1u << 6))) {} }

void board_init(void)
{
    FLASH_ACR = (FLASH_ACR & ~7u) | 2u | (1u << 4);   /* 2 états d'attente, prélecture */
    RCC_CR |= 1u << 16;                               /* HSE */
    uint32_t i = 0;
    while (!(RCC_CR & (1u << 17)) && ++i < 500000u) {}
    if (RCC_CR & (1u << 17)) {
        RCC_CFGR = (RCC_CFGR & ~((0xFu << 18) | (3u << 16) | (7u << 8))) | (7u << 18) | (1u << 17) | (1u << 16) | (4u << 8);
        sysclk = 72000000u;
    } else {
        RCC_CFGR = (RCC_CFGR & ~((0xFu << 18) | (3u << 16) | (7u << 8))) | (14u << 18) | (4u << 8);
        sysclk = 64000000u;
    }
    RCC_CR |= 1u << 24;
    while (!(RCC_CR & (1u << 25))) {}
    RCC_CFGR = (RCC_CFGR & ~3u) | 2u;
    while (((RCC_CFGR >> 2) & 3u) != 2u) {}
    RCC_APB2ENR |= (1u << 0) | (1u << 2) | (1u << 14);   /* AFIO, GPIOA, USART1 */
    (void)RCC_APB2ENR;
    GPIOA_CRH = (GPIOA_CRH & ~0xFF0u) | (0xBu << 4) | (0x4u << 8);   /* PA9 sortie AF 50 MHz, PA10 entrée flottante */
    USART1_CR1 = 0;
    USART1_BRR = (sysclk + 250000u) / 500000u;
    USART1_CR1 = (1u << 13) | (1u << 5) | (1u << 3) | (1u << 2);
    REG(0xE000E104) = 1u << (37 - 32);
    DEMCR |= 1u << 24;
    DWT_CYCCNT = 0;
    DWT_CTRL |= 1u;
}
