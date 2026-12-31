# Processor-in-the-loop replay of the twin (FIT IoT-LAB)

Single-precision C port of the twin step (`firmware/twin.c`), replayed step by step on three microcontrollers of the
FIT IoT-LAB testbed: STM32L475 (Cortex-M4F, 80 MHz, Saclay), STM32F103 (Cortex-M3, 72 MHz, Grenoble) and STM32WL55
(Cortex-M4 without FPU, 48 MHz, Grenoble).

| Path | Content |
|---|---|
| `firmware/` | bare-metal firmware: twin port, PIL protocol (`pil.c`), one hardware layer per board, linker scripts, `Makefile` (`make l475`, `make f103`, `make wl55`, `OPT=-O0/-Os/-O3`) |
| `tools/rejeu.py` | host replay (run on the testbed front-end): info, self-test, flight replay with equivalence check, cache test, power benches |
| `tools/generer_traces.py` | records the 20 twin inputs and the double-precision reference outputs of the 44-flight lot from the simulator (`python3 generer_traces.py traces lot44`) |
| `tools/campagne_*.sh` | campaigns run on the testbed (experiments 467631, 468100, 468138) |
| `results/` | raw summaries per experiment and board (`resume_rejeu.json`, `autotest.txt`, `cache.json`, `bench.json`), energy synthesis of the STM32F103 boards |
| `figure_pil.py`, `pil_synthese.json` | Figure 7 and Table 10 of the article |

The power traces (OML files, about 250 MB) are not stored in git; they are available from the authors on request.
