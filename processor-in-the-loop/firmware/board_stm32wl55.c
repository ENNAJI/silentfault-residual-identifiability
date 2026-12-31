/* ST NUCLEO-WL55JC (STM32WL55JC, cœur Cortex-M4 SANS FPU, CPU1) : 48 MHz (MSI plage 11), LPUART1 PA2/PA3 relayée par le
 * ST-LINK, 115 200 bauds. Le cœur Cortex-M0+ (CPU2) reste à l'arrêt. Grenoble, nœuds nucleo-wl55jc de FIT IoT-LAB. */
#include "board.h"

#define RCC_CR REG(0x58000000)
#define RCC_AHB2ENR REG(0x5800004C)
#define RCC_APB1ENR2 REG(0x5800005C)
#define FLASH_ACR REG(0x58004000)
#define GPIOA_MODER REG(0x48000000)
#define GPIOA_OSPEEDR REG(0x48000008)
#define GPIOA_AFRL REG(0x48000020)
#define LPUART1_CR1 REG(0x40008000)
#define LPUART1_BRR REG(0x4000800C)
#define LPUART1_ISR REG(0x4000801C)
#define LPUART1_ICR REG(0x40008020)
#define LPUART1_RDR REG(0x40008024)
#define LPUART1_TDR REG(0x40008028)

#define RXBUF 4096u
static volatile uint8_t rxbuf[RXBUF];
static volatile uint32_t rx_head, rx_tail, rx_ovr;
static uint32_t sysclk = 4000000u;

const char *board_name(void) { return "STM32WL55 Cortex-M4 no FPU (nucleo-wl55jc)"; }
uint32_t board_sysclk(void) { return sysclk; }
uint32_t board_baud(void) { return 115200u; }
uint32_t board_rx_overrun(void) { return rx_ovr; }

void board_cache(int on)
{
    const uint32_t bits = (1u << 8) | (1u << 9) | (1u << 10);   /* prélecture, cache d'instructions, cache de données */
    if (on) FLASH_ACR |= bits; else FLASH_ACR &= ~bits;
}

/* Nommée comme sur les autres cartes pour partager startup.c ; placée aux IRQ 36 à 38 (LPUART1 = 38 sur le CPU1). */
void USART1_IRQHandler(void)
{
    if (LPUART1_ISR & (1u << 3)) { LPUART1_ICR = 1u << 3; rx_ovr++; }
    while (LPUART1_ISR & (1u << 5)) {
        uint8_t c = (uint8_t)LPUART1_RDR;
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
    while (!(LPUART1_ISR & (1u << 7))) {}
    LPUART1_TDR = c;
}

void board_tx_flush(void) { while (!(LPUART1_ISR & (1u << 6))) {} }

void board_init(void)
{
    /* 2 états d'attente (plage de tension 1 par défaut) avant de passer le MSI de 4 à 48 MHz */
    FLASH_ACR = (FLASH_ACR & ~7u) | 2u | (1u << 8) | (1u << 9) | (1u << 10);
    while ((FLASH_ACR & 7u) != 2u) {}
    while (!(RCC_CR & (1u << 1))) {}                              /* MSIRDY */
    RCC_CR = (RCC_CR & ~(0xFu << 4)) | (11u << 4) | (1u << 3);   /* MSIRANGE = 11 (48 MHz), MSIRGSEL */
    while (!(RCC_CR & (1u << 1))) {}
    sysclk = 48000000u;
    RCC_AHB2ENR |= 1u << 0;                                       /* GPIOA */
    RCC_APB1ENR2 |= 1u << 0;                                      /* LPUART1 (horloge noyau : PCLK1 par défaut) */
    (void)RCC_APB1ENR2;
    GPIOA_MODER = (GPIOA_MODER & ~(0xFu << 4)) | (0xAu << 4);     /* PA2, PA3 en fonction alternée */
    GPIOA_OSPEEDR |= 0xFu << 4;
    GPIOA_AFRL = (GPIOA_AFRL & ~(0xFFu << 8)) | (0x88u << 8);     /* AF8 = LPUART1 */
    LPUART1_CR1 = 0;
    LPUART1_BRR = (uint32_t)((256ull * sysclk + 57600u) / 115200u);
    LPUART1_CR1 = (1u << 5) | (1u << 3) | (1u << 2) | 1u;         /* RXNEIE, TE, RE, UE */
    REG(0xE000E104) = (1u << (36 - 32)) | (1u << (37 - 32)) | (1u << (38 - 32));
    DEMCR |= 1u << 24;
    DWT_CYCCNT = 0;
    DWT_CTRL |= 1u;
}
