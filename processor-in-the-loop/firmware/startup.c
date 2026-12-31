/* Démarrage minimal Cortex-M3/M4 commun aux deux cartes : vecteurs (SysTick, USART1 = IRQ 37), .data, .bss, FPU si présente. */
#include <stdint.h>

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
int main(void);
void SysTick_Handler(void);
void USART1_IRQHandler(void);

void Reset_Handler(void)
{
    uint32_t *s = &_sidata, *d = &_sdata;
    while (d < &_edata) *d++ = *s++;
    for (d = &_sbss; d < &_ebss;) *d++ = 0;
#if defined(__ARM_FP)
    /* FPU (CP10, CP11) activée avant main : le prologue de main peut déjà utiliser les registres flottants */
    *(volatile uint32_t *)0xE000ED88 |= 0xFu << 20;
    __asm volatile("dsb\n isb");
#endif
    main();
    for (;;) {}
}

static void Default_Handler(void) { for (;;) {} }

__attribute__((section(".isr_vector"), used)) static void (*const vectors[16 + 68])(void) = {
    (void (*)(void))&_estack, Reset_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, 0, 0, 0, 0, Default_Handler, Default_Handler, 0, Default_Handler, SysTick_Handler,
    [16 + 37] = USART1_IRQHandler,
#if defined(BOARD_WL55)
    [16 + 36] = USART1_IRQHandler, [16 + 38] = USART1_IRQHandler,   /* STM32WL55 : LPUART1 = IRQ 38 */
#endif
};
