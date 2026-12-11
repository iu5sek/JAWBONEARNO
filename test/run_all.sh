#!/usr/bin/env bash
# Lancia tutte le prove su PC (serve solo gcc e python3). Exit 0 = tutto superato.
set -euo pipefail
cd "$(dirname "$0")"
echo "=== Guardia missione e fallback: logica con flash simulata ==="; ./run_test.sh | tail -1
echo "=== Percorso completo fix -> perdita del fix -> fallback (codice reale dello scheduler) ==="; ./run_scheduler_test.sh | tail -1
