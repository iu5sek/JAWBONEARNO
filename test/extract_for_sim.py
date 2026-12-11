#!/usr/bin/env python3
"""Estrae dal codice reale i tratti da provare su PC (nessuna copia a mano):
   - utilities.c: letterize, forbidden_grids, is_position_geofenced, get_mh
   - WSPRbeacon.c: get_slot_time, tx_blocked_by_geofence e lo scheduler fino allo stato 60
   - main.c: blocco della guardia missione (con il fallback)"""
import re, sys, pathlib
base = pathlib.Path(__file__).resolve().parent.parent

def blocco_funzione(src, inizio):
    """Testo dall'intestazione fino alla graffa che chiude la funzione."""
    i = src.index(inizio)
    j = src.index('{', i)
    depth, k = 0, j
    while True:
        c = src[k]
        if c == '{': depth += 1
        elif c == '}':
            depth -= 1
            if depth == 0: return src[i:k+1]
        k += 1

u = (base / 'utilities.c').read_text(encoding='utf-8', errors='replace')
a = u.index('char letterize(int x) {')
i_g = u.index('/* Quadranti Maidenhead (4 caratteri)')
g_end = u.index('};', u.index('forbidden_grids[]', i_g)) + 2
util = (blocco_funzione(u, 'char letterize(int x) {') + '\n\n' + u[i_g:g_end] + '\n\n' +
        blocco_funzione(u, 'int is_position_geofenced(double lat, double lon) {') + '\n\n' +
        blocco_funzione(u, 'char* get_mh(double lat, double lon, int size) {') + '\n')
(pathlib.Path(__file__).parent / 'util_extract.inc').write_text(util, encoding='utf-8')

w = (base / 'WSPRbeacon.c').read_text(encoding='utf-8', errors='replace')
s = w.index('static void get_slot_time(')
e = w.index('\tif (SEQ==70)')
sched = w[s:e] + '\n    return 0;\n}\n'
(pathlib.Path(__file__).parent / 'sched_extract.inc').write_text(sched, encoding='utf-8')

m = (base / 'main.c').read_text(encoding='utf-8', errors='replace')
i = m.index('MODIFICA (rev.4)'); i = m.rfind('/*', 0, i)
j = m.index('>>> FINE MODIFICA <<<'); j = m.index('*/', j) + 2
(pathlib.Path(__file__).parent / 'mission_block.inc').write_text(m[i:j] + '\n', encoding='utf-8')
print("estratti: util %d byte, scheduler %d byte, guardia %d byte" % (len(util), len(sched), j - i))
