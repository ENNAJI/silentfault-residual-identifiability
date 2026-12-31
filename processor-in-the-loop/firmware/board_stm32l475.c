/* ST B-L475E-IOT01A (STM32L475, Cortex-M4F) : 80 MHz (PLL sur MSI 4 MHz), USART1 PB6/PB7 relayée par le ST-LINK, 115 200 bauds. */
#include "board.h"

#define RCC_CR REG(0x40021000)
#define RCC_CFGR REG(0x40021008)
#define RCC_PLLCFGR REG(0x4002100C)
#define RCC_AHB2ENR REG(0x4002104C)
#define RCC_APB2ENR REG(0x40021060)
#define FLASH_ACR REG(0x40022000)
#define GPIOB_MODER REG(0x48000400)
#define GPIOB_OSPEEDR REG(0x48000408)
#define GPIOB_AFRL REG(0x48000420)
#define USART1_CR1 REG(0x40013800)
#define USART1_BRR REG(0x4001380C)
#define USART1_ISR REG(0x4001381C)
#define USART1_ICR REG(0x40013820)
#define USART1_RDR REG(0x40013824)
#define USART1_TDR REG(0x40013828)

#define RXBUF 4096u
static volatile uint8_t rxbuf[RXBUF];
static volatile uint32_t rx_head, rx_tail, rx_ovr;
static uint32_t sysclk = 4000000u;

const char *board_name(void) { return "STM32L475 Cortex-M4F (st-iotnode)"; }
uint32_t board_sysclk(void) { return sysclk; }
uint32_t board_baud(void) { return 115200u; }
uint32_t board_rx_overrun(void) { return rx_ovr; }

void board_cache(int on)
{
    const uint32_t bits = (1u << 8) | (1u << 9) | (1u << 10);   /* prélecture, cache d'instructions, cache de données */
    if (on) FLASH_ACR |= bits; else FLASH_ACR &= ~bits;
}

void USART1_IRQHandler(void)
{
    if (USART1_ISR & (1u << 3)) { USART1_ICR = 1u << 3; rx_ovr++; }
    while (USART1_ISR & (1u << 5)) {
        uint8_t c = (uint8_t)USART1_RDR;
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
    while (!(USART1_ISR & (1u << 7))) {}
    USART1_TDR = c;
}

void board_tx_flush(void) { while (!(USART1_ISR & (1u << 6))) {} }

void board_init(void)
{
    FLASH_ACR = (FLASH_ACR & ~7u) | 4u | (1u << 8) | (1u << 9) | (1u << 10);
    while ((FLASH_ACR & 7u) != 4u) {}
    RCC_PLLCFGR = 1u | (0u << 4) | (40u << 8) | (1u << 24);   /* MSI, M = 1, N = 40, R = 2 */
    RCC_CR |= 1u << 24;
    for (uint32_t i = 0; i < 1000000u && !(RCC_CR & (1u << 25)); i++) {}
    if (RCC_CR & (1u << 25)) {
        RCC_CFGR = (RCC_CFGR & ~3u) | 3u;
        while (((RCC_CFGR >> 2) & 3u) != 3u) {}
        sysclk = 80000000u;
    }
    RCC_AHB2ENR |= 1u << 1;
    RCC_APB2ENR |= 1u << 14;
    (void)RCC_APB2ENR;
    GPIOB_MODER = (GPIOB_MODER & ~(0xFu << 12)) | (0xAu << 12);
    GPIOB_OSPEEDR |= 0xFu << 12;
    GPIOB_AFRL = (GPIOB_AFRL & ~(0xFFu << 24)) | (0x77u << 24);
    USART1_CR1 = 0;
    USART1_BRR = (sysclk + 57600u) / 115200u;
    USART1_CR1 = (1u << 5) | (1u << 3) | (1u << 2) | 1u;
    REG(0xE000E104) = 1u << (37 - 32);
    DEMCR |= 1u << 24;
    DWT_CYCCNT = 0;
    DWT_CTRL |= 1u;
}
