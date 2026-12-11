#!/usr/bin/env python3
"""
genera_quadranti_vietati.py - JAWBONEARNO

Genera la lista dei quadranti Maidenhead a 4 caratteri (2 gradi lon x 1 grado lat) in cui
il beacon NON deve trasmettere, partendo dai confini reali dei paesi (Natural Earth,
admin 0, scala 1:50m) invece che da rettangoli approssimati.

Regola (documentata e ripetibile):
  un quadrante e' vietato se le terre dei paesi vietati sono
    - almeno la META' delle terre emerse del quadrante, e
    - almeno il 5% della superficie totale del quadrante (esclude quadranti di mare
      aperto con solo un isolotto).
  La Russia e' considerata solo a ovest di 60 gradi E (fino agli Urali).

Metodo: scansione per righe di latitudine (passo PASSO_LAT gradi). Per ogni riga si
calcolano gli intervalli di longitudine "dentro" ogni paese (regola pari/dispari, che
gestisce anche le enclave), e se ne misura la sovrapposizione con ogni quadrante.

Solo libreria standard. Dati:
  https://raw.githubusercontent.com/nvkelso/natural-earth-vector/master/geojson/ne_50m_admin_0_countries.geojson

Uso:
  python3 tools/genera_quadranti_vietati.py ne_50m_admin_0_countries.geojson > quadranti.c
"""
import json
import math
import sys
from collections import defaultdict

# Paesi vietati: codice ISO a 3 lettere (campo ADM0_A3 di Natural Earth) -> nome nel commento
PAESI = {
    'YEM': 'Yemen', 'PRK': 'Corea del Nord', 'UKR': 'Ucraina', 'RUS': 'Russia (ovest di 60E)',
    'SDN': 'Sudan', 'MMR': 'Myanmar', 'IRN': 'Iran', 'ISR': 'Israele', 'PSX': 'Palestina',
    'LBN': 'Libano', 'COD': 'RD Congo', 'PAK': 'Pakistan', 'AFG': 'Afghanistan', 'VEN': 'Venezuela',
}
LIMITE_EST = {'RUS': 60.0}          # longitudine massima considerata per paese
SOGLIA_TERRE = 0.50                 # quota minima delle terre del quadrante
SOGLIA_AREA = 0.05                  # quota minima della superficie del quadrante
PASSO_LAT = 0.05                    # gradi tra due righe di scansione


def anelli(geom):
    """Restituisce tutti gli anelli (esterni e buchi) di un Polygon o MultiPolygon."""
    if geom['type'] == 'Polygon':
        return geom['coordinates']
    if geom['type'] == 'MultiPolygon':
        return [r for poly in geom['coordinates'] for r in poly]
    return []


def quadrante(lon_ovest, lat_sud):
    """Locatore a 4 caratteri dello spigolo sud-ovest di un quadrante 2x1 gradi."""
    lo, la = lon_ovest + 180.0, lat_sud + 90.0
    return (chr(ord('A') + int(lo // 20)) + chr(ord('A') + int(la // 10))
            + str(int((lo % 20) // 2)) + str(int(la % 10)))


def unione(intervalli):
    """Unisce intervalli [a, b] sovrapposti."""
    out = []
    for a, b in sorted(intervalli):
        if out and a <= out[-1][1]:
            out[-1][1] = max(out[-1][1], b)
        else:
            out.append([a, b])
    return out


def sovrapposizione(intervalli, x0, x1):
    return sum(max(0.0, min(b, x1) - max(a, x0)) for a, b in intervalli)


def main(percorso):
    dati = json.load(open(percorso, encoding='utf-8'))

    # Lati dei poligoni raggruppati per fascia di 1 grado di latitudine
    fasce = defaultdict(list)          # fascia -> [(paese, x1, y1, x2, y2)]
    bbox = {}
    for f in dati['features']:
        a3 = f['properties']['ADM0_A3']
        for anello in anelli(f['geometry']):
            for (x1, y1), (x2, y2) in zip(anello, anello[1:]):
                if y1 == y2:
                    continue
                for fascia in range(math.floor(min(y1, y2)), math.floor(max(y1, y2)) + 1):
                    fasce[fascia].append((a3, x1, y1, x2, y2))
                if a3 in PAESI:
                    b = bbox.setdefault(a3, [x1, y1, x1, y1])
                    b[0], b[1] = min(b[0], x1, x2), min(b[1], y1, y2)
                    b[2], b[3] = max(b[2], x1, x2), max(b[3], y1, y2)
    mancanti = set(PAESI) - set(bbox)
    if mancanti:
        sys.exit(f"ERRORE: paesi non trovati nel file: {sorted(mancanti)}")

    # Quadranti candidati: quelli che toccano il riquadro di almeno un paese vietato
    candidati = set()
    for a3, (x0, y0, x1, y1) in bbox.items():
        x1 = min(x1, LIMITE_EST.get(a3, 180.0))
        for lon in range(int(math.floor(x0 / 2) * 2), int(math.ceil(x1)), 2):
            for lat in range(int(math.floor(y0)), int(math.ceil(y1))):
                candidati.add((lon, lat))

    terre = defaultdict(float)                   # quadrante -> lunghezza*passo di terre
    vietate = defaultdict(float)                 # quadrante -> idem, solo paesi vietati
    per_paese = defaultdict(lambda: defaultdict(float))
    righe = defaultdict(list)
    for lon, lat in candidati:
        righe[lat].append(lon)

    for lat_q, lons in righe.items():
        n = int(round(1.0 / PASSO_LAT))
        for k in range(n):
            y = lat_q + (k + 0.5) * PASSO_LAT
            incroci = defaultdict(list)
            for a3, x1, y1, x2, y2 in fasce.get(math.floor(y), ()):
                if (y1 <= y < y2) or (y2 <= y < y1):
                    incroci[a3].append(x1 + (y - y1) * (x2 - x1) / (y2 - y1))
            int_paese = {}
            for a3, xs in incroci.items():
                xs.sort()
                iv = [[xs[i], xs[i + 1]] for i in range(0, len(xs) - 1, 2)]
                if a3 in LIMITE_EST:
                    lim = LIMITE_EST[a3]
                    iv = [[a, min(b, lim)] for a, b in iv if a < lim]
                int_paese[a3] = iv
            tutte = unione([i for iv in int_paese.values() for i in iv])
            vie = unione([i for a3, iv in int_paese.items() if a3 in PAESI for i in iv])
            for lon in lons:
                q = (lon, lat_q)
                terre[q] += sovrapposizione(tutte, lon, lon + 2) * PASSO_LAT
                vietate[q] += sovrapposizione(vie, lon, lon + 2) * PASSO_LAT
                for a3 in PAESI:
                    if a3 in int_paese:
                        per_paese[q][a3] += sovrapposizione(int_paese[a3], lon, lon + 2) * PASSO_LAT

    # Selezione e attribuzione al paese prevalente nel quadrante
    gruppi = defaultdict(list)
    for q in candidati:
        area_q = 2.0 * 1.0
        if vietate[q] <= 0 or terre[q] <= 0:
            continue
        if vietate[q] / terre[q] >= SOGLIA_TERRE and vietate[q] / area_q >= SOGLIA_AREA:
            prevalente = max(per_paese[q].items(), key=lambda kv: kv[1])[0]
            gruppi[prevalente].append(quadrante(*q))

    totale = sum(len(v) for v in gruppi.values())
    print("/* Quadranti Maidenhead (4 caratteri) in cui la trasmissione e' vietata.")
    print("   GENERATO da tools/genera_quadranti_vietati.py - non modificare a mano.")
    print("   Fonte: Natural Earth admin 0, 1:50m. Regola: paesi vietati >= 50% delle terre del")
    print("   quadrante e >= 5% della sua superficie. Russia solo a ovest di 60E.")
    print(f"   Totale {totale} quadranti. */")
    print("static const char *forbidden_grids[] = {")
    for a3 in PAESI:
        lista = sorted(set(gruppi.get(a3, [])))
        if not lista:
            continue
        print(f"    /* {PAESI[a3]}: {len(lista)} */")
        for i in range(0, len(lista), 13):
            print("    " + ",".join(f'"{g}"' for g in lista[i:i + 13]) + ",")
    print("    NULL")
    print("};")


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
