#!/bin/bash
# Campagne PIL v2 sur FIT IoT-LAB (expériences 467630 : m3-9, m3-10 ; 467631 : st-iotnode-1..9). À lancer sur le frontal Saclay.
#   st-iotnode-1..6 (-O2) : rejeu du lot de 44 vols (équivalence à grande échelle), puis loi d'attitude, cache, banc
#   st-iotnode-7/8/9 (-O0/-Os/-O3) : autotest, loi d'attitude, un vol (sensibilité au compilateur)
#   m3-9, m3-10 (Cortex-M3 sans FPU, mesure de consommation) : autotest, attitude, 2 vols, cache, bancs d'énergie
cd ~/twin-pil
OUT=resultats/v2
mkdir -p $OUT
R="python3 rejeu.py"
LOT=(traces/lot44/*.a7tr)
ATT="traces/att_PID_doublet.a1at traces/att_INDI_doublet.a1at traces/att_INDISM_doublet.a1at traces/att_INDI_rect_gusts.a1at"

base() {   # infos et autotest
  local n=$1 f=$2 d=$OUT/$1
  mkdir -p $d
  $R --noeud $n --freq $f --sortie $d info; sleep 1
  $R --noeud $n --freq $f --sortie $d autotest; sleep 1
}

lot_part() {   # st-iotnode-k : vols k, k+6, k+12...
  local n=st-iotnode-$1 k=$1 d=$OUT/st-iotnode-$1
  base $n 80e6
  local mine=()
  for ((i = k - 1; i < ${#LOT[@]}; i += 6)); do mine+=("${LOT[$i]}"); done
  $R --noeud $n --sortie $d/lot rejeu "${mine[@]}"; sleep 1
  case $k in
    1) $R --noeud $n --sortie $d attitude $ATT ;;
    2) $R --noeud $n --sortie $d cache ;;
    3) $R --noeud $n --sortie $d bench 0:30,1:30,3:30 ;;
  esac
}

variant() {   # st-iotnode-7/8/9 : variantes de compilation
  local n=st-iotnode-$1 d=$OUT/st-iotnode-$1
  base $n 80e6
  $R --noeud $n --sortie $d attitude $ATT; sleep 1
  $R --noeud $n --sortie $d rejeu traces/motor_cruise_PID.a7tr
}

m3() {
  local n=$1 d=$OUT/$1
  base $n 72e6
  $R --noeud $n --freq 72e6 --sortie $d attitude $ATT; sleep 1
  $R --noeud $n --freq 72e6 --sortie $d rejeu traces/nofault_rect_PID.a7tr traces/motor_cruise_PID.a7tr; sleep 1
  $R --noeud $n --freq 72e6 --sortie $d cache; sleep 1
  $R --noeud $n --freq 72e6 --sortie $d bench 2:60,0:60,2:60,3:60,1:60,2:60
}

for k in 1 2 3 4 5 6; do lot_part $k > $OUT/log_st-iotnode-$k.txt 2>&1 & done
for k in 7 8 9; do variant $k > $OUT/log_st-iotnode-$k.txt 2>&1 & done
for n in m3-9 m3-10; do m3 $n > $OUT/log_$n.txt 2>&1 & done
wait
echo "FIN $(date -u +%FT%TZ)" > $OUT/FIN
