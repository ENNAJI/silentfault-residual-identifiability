# Micrologiciel de validation sur carte (PIL) v2 — FIT IoT-LAB. Chaîne : gcc-arm-none-eabi du frontal.
#   make l475            STM32L475 (st-iotnode), -O2        -> pil_l475_O2.elf
#   make l475 OPT=-O0    variantes d'optimisation           -> pil_l475_O0.elf ...
#   make f103            STM32F103 (nœud M3), sans FPU, -O2 -> pil_f103_O2.elf
#   make wl55            STM32WL55 (nucleo-wl55jc), Cortex-M4 sans FPU, -O2 -> pil_wl55_O2.elf
TOOL ?= /opt/gcc-arm-none-eabi-9-2020-q2-update/bin/arm-none-eabi-
CC = $(TOOL)gcc
SIZE = $(TOOL)size
OPT ?= -O2
TAG = $(subst -,,$(OPT))
COMMON = -mthumb $(OPT) -std=c11 -Wall -Wextra -Wdouble-promotion -ffp-contract=off -fsingle-precision-constant \
         -ffunction-sections -fdata-sections -g -DPIL_OPT=\"$(OPT)\"
LIBS = -Wl,--gc-sections --specs=nano.specs --specs=nosys.specs -u _printf_float -lm
SRC = pil.c startup.c twin.c attitude.c

l475: $(SRC) board_stm32l475.c
	$(CC) -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard $(COMMON) $(SRC) board_stm32l475.c -T stm32l475.ld $(LIBS) -o pil_l475_$(TAG).elf
	$(SIZE) pil_l475_$(TAG).elf

f103: $(SRC) board_stm32f103.c
	$(CC) -mcpu=cortex-m3 -mfloat-abi=soft $(COMMON) $(SRC) board_stm32f103.c -T stm32f103.ld $(LIBS) -o pil_f103_$(TAG).elf
	$(SIZE) pil_f103_$(TAG).elf

wl55: $(SRC) board_stm32wl55.c
	$(CC) -mcpu=cortex-m4 -mfloat-abi=soft -DBOARD_WL55 $(COMMON) $(SRC) board_stm32wl55.c -T stm32wl55.ld $(LIBS) -o pil_wl55_$(TAG).elf
	$(SIZE) pil_wl55_$(TAG).elf

clean:
	rm -f pil_*.elf
