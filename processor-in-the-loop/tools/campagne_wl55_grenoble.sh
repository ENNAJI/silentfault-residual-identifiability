#!/bin/bash
# Campagne PIL v2 sur nucleo-wl55jc (STM32WL55, Cortex-M4 sans FPU, 48 MHz) à Grenoble, exp 468138 : remplace les tests
# st-iotnode (STM32L475) perdus à Saclay le 31/12/2026 (site hors service, cartes L475 disponibles seulement à Saclay).
#   wl-1, wl-2 (-O2) : lot de 44 vols (moitié chacun), puis wl-1 attitude + bancs d'énergie, wl-2 cache
#   wl-3 (-O0), wl-4 (-O3), wl-5 (-Os) : autotest, loi d'attitude, un vol (sensibilité au compilateur)
cd ~/twin-pil
OUT=resultats/wl55
mkdir -p $OUT
R="python3 rejeu.py"
F=48e6
LOT=(traces/lot44/*.a7tr)
ATT="traces/att_PID_doublet.a1at traces/att_INDI_doublet.a1at traces/att_INDISM_doublet.a1at traces/att_INDI_rect_gusts.a1at"

base() { local n=$1 d=$OUT/$1; mkdir -p $d; $R --noeud $n --freq $F --sortie $d info; sleep 1; $R --noeud $n --freq $F --sortie $d autotest; sleep 1; }

lot() {
  local n=nucleo-wl55jc-$1 k=$2 d=$OUT/nucleo-wl55jc-$1
  base $n
  local mine=()
  for ((i = k; i < ${#LOT[@]}; i += 2)); do mine+=("${LOT[$i]}"); done
  $R --noeud $n --freq $F --sortie $d/lot rejeu "${mine[@]}"; sleep 1
  if [ $1 = 1 ]; then
    $R --noeud $n --freq $F --sortie $d attitude $ATT; sleep 1
    $R --noeud $n --freq $F --sortie $d bench 2:60,0:60,2:60,3:60,1:60,2:60
  else
    $R --noeud $n --freq $F --sortie $d cache
  fi
}

variant() {
  local n=nucleo-wl55jc-$1 d=$OUT/nucleo-wl55jc-$1
  base $n
  $R --noeud $n --freq $F --sortie $d attitude $ATT; sleep 1
  $R --noeud $n --freq $F --sortie $d rejeu traces/motor_cruise_PID.a7tr; sleep 1
  $R --noeud $n --freq $F --sortie $d cache
}

lot 1 0 > $OUT/log_wl-1.txt 2>&1 &
lot 2 1 > $OUT/log_wl-2.txt 2>&1 &
for k in 3 4 5; do variant $k > $OUT/log_wl-$k.txt 2>&1 & done
wait
echo "FIN $(date -u +%FT%TZ)" > $OUT/FIN
