#!/usr/bin/env bash
# Estrae il blocco della guardia da main.c e lo prova sul PC. Exit 0 = prove superate.
set -euo pipefail
cd "$(dirname "$0")"
sed -n '/MODIFICA (rev.4)/,/>>> FINE MODIFICA <<</p' ../main.c > mission_block.inc
[ -s mission_block.inc ] || { echo "ERRORE: blocco della guardia non trovato in main.c"; exit 2; }
gcc -std=gnu11 -Wall -Wextra -Wno-unused-function -Wno-unused-variable -O1 -o test_guardia test_guardia.c -lm
./test_guardia
