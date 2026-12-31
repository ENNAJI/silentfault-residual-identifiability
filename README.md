# Physical residual identifiability of a listen-only digital twin for silent-fault detection in fixed-wing UAV avionics

Code, raw results and figures of the article

> Mohamed Ennaji, Firdaous Marzouk, Abdelmajid Badri, Walid Abouzoul, Mohamed Badia, Ossama Merroun, Anass Sakim, Said Sobhi,
> *Physical residual identifiability of a listen-only digital twin for silent-fault detection in fixed-wing UAV avionics*,
> submitted to *Aerospace Science and Technology*, 2027.

Identifiability of silent faults from physical residuals: false-alarm bound (T1), detection (T2), independent plant (I1, I2) and the campaigns B3I1 (air-data ablation), B3I2 (minimum detectable amplitude), B3I3 (turbulence) and B3I4 (intermittent and simultaneous faults).

Simulation results, plus a processor-in-the-loop replay of the twin on three microcontrollers of the FIT IoT-LAB testbed (STM32L475, STM32F103, STM32WL55). No flight data were produced for this article.

## Contents

| Path | Content |
|---|---|
| `simulator/` | six-degree-of-freedom simulator, control laws, timing models, digital-twin monitor and campaign scripts (`X1-c/`) |
| `results/` | raw results of the campaigns (CSV, JSON, NPZ) |
| `figures/` | figures of the article (PDF) |
| `processor-in-the-loop/` | single-precision firmware of the twin, replay tools and raw IoT-LAB results (Section 3.4, Table 10, Figure 7; see its README) |

## Requirements and use

Python ≥ 3.10 with the packages of `requirements.txt` (`pip install -r requirements.txt`). Campaign scripts write their CSV files next to the published results; every flight is defined by its seed, so the published files can be regenerated exactly. See the docstring at the top of each script for its campaigns and options.

## Licence

Code: MIT (`LICENSE`). Results, data and figures: CC BY 4.0 (`LICENSE-data`).

## Citation

See `CITATION.cff`. Please cite the article once published.

## Contact

Mohamed Ennaji, DELTA, ENSAM, Hassan II University, Casablanca, Morocco — mohamed.ennaji@ensam-casa.ma
