#!/bin/sh
# Roda NA PLACA: touch-guiado.sh <nn>  -> carrega o firmware candidato nn e guia os toques
# pela tela (5 s por posição), gravando evtest com horário em /tmp/guiado<nn>.txt
n=$1; f=$(ls /lib/firmware/silead/cand/$n-*.fw)
cp $f /tmp/fw/silead/gsl1680-ainol-novo7.fw; rmmod silead 2>/dev/null; modprobe silead; sleep 3
ev=$(grep -l silead /sys/class/input/event*/device/name | cut -d/ -f5)
T=/dev/tty1; clear > $T
printf "\n\n   FIRMWARE %s\n   Prepare-se... comeca em 3 s\n" "$n" > $T; sleep 3
date +%s > /tmp/guiado$n.t0
timeout 33 evtest /dev/input/$ev > /tmp/guiado$n.txt 2>&1 &
for p in "1 SUPERIOR ESQUERDO" "2 SUPERIOR DIREITO" "3 INFERIOR DIREITO" "4 INFERIOR ESQUERDO" "5 CENTRO" "6 SOLTE (nao toque)"; do
  clear > $T; printf "\n\n\n      FIRMWARE %s\n\n   >>> SEGURE O DEDO NO:\n\n       %s\n" "$n" "$p" > $T; sleep 5
done
clear > $T; printf "\n\n   FIRMWARE %s: FIM\n" "$n" > $T
