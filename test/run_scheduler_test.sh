#!/usr/bin/env bash
# Simula l'intero percorso fix -> perdita del fix -> fallback con il codice reale del firmware.
set -euo pipefail
cd "$(dirname "$0")"
python3 extract_for_sim.py > /dev/null
gcc -std=gnu11 -Wall -Wextra -Wno-unused-function -Wno-unused-variable -Wno-unused-but-set-variable -Wno-unused-parameter -Wno-format-security -O1 -o test_scheduler test_scheduler.c -lm
./test_scheduler
