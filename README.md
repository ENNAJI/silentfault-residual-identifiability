# Physical residual identifiability of a listen-only digital twin for silent-fault detection in fixed-wing UAV avionics

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.25866546.svg)](https://doi.org/10.5281/zenodo.25866546)

Code, raw results and figures of the article

> Mohamed Ennaji, Firdaous Marzouk, Abdelmajid Badri, Walid Abouzoul, Mohamed Badia, Ossama Merroun, Anass Sakim, Said Sobhi,
> *Physical residual identifiability of a listen-only digital twin for silent-fault detection in fixed-wing UAV avionics*,
> submitted to *Aerospace Science and Technology*, 2027.

Identifiability of silent faults from physical residuals: false-alarm bound (T1), detection (T2), independent plant (I1, I2) and the boundary campaigns of the article:

| Article | File | Campaign |
|---|---|---|
| D1 | `results/B3I1.csv` | air-data ablation |
| D2 | `results/B3I2.csv` | minimum detectable amplitude |
| D3 | `results/B3I3.csv` | turbulence intensity |
| D4 | `results/B3I4.csv` | intermittent and simultaneous faults |
| D5 | `results/B3C1.csv` | sensor-only sideslip (`twin.AIRDATA` = `beta_zero`, `beta_ay`) |
| D6 | `results/B3C2.csv` | sensitivity to the windows, the confirmation and the calibration interval |
| Section 3.3 | `results/B3C3_alarmes_par_voie.csv` | post-hoc per-channel alarms from the recorded residuals |

D5 and D6 are produced by `simulator/X1-c/campagnes_B3_complements.py`, the per-channel analysis by `simulator/X1-c/analyse_alarmes_par_voie.py`.

The evidence follows a verification ladder: model-in-the-loop simulation campaigns, software-in-the-loop replay of the single-precision C port on a PC (`processor-in-the-loop/results/sil_natif/`) and processor-in-the-loop replay of the same code on three microcontrollers of the FIT IoT-LAB testbed (STM32L475, STM32F103, STM32WL55). No flight data were produced for this article.

## Contents

| Path | Content |
|---|---|
| `simulator/` | six-degree-of-freedom simulator, control laws, timing models, digital-twin monitor and campaign scripts (`X1-c/`) |
| `results/` | raw results of the campaigns (CSV, JSON, NPZ) |
| `figures/` | figures of the article (PDF, PNG); `figures/scripts/` regenerates the complementary figures from `results/` and `simulator/` |
| `processor-in-the-loop/` | single-precision firmware of the twin, replay tools and raw IoT-LAB results (Section 3.4, Table 11, Figure 11; see its README) |

## Requirements and use

Python ≥ 3.10 with the packages of `requirements.txt` (`pip install -r requirements.txt`). Campaign scripts write their CSV files next to the published results; every flight is defined by its seed, so the published files can be regenerated exactly. See the docstring at the top of each script for its campaigns and options.

## Licence

Code: MIT (`LICENSE`). Results, data and figures: CC BY 4.0 (`LICENSE-data`).

## Citation

See `CITATION.cff`. Archived on Zenodo: version 1.0.0, https://doi.org/10.5281/zenodo.25866547 (all versions: https://doi.org/10.5281/zenodo.25866546). Please cite the article once published.

## Contact

Mohamed Ennaji, DELTA, ENSAM, Hassan II University, Casablanca, Morocco — mohamed.ennaji@ensam-casa.ma
