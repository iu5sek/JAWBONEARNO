# JAWBONEARNO – revisione 5 (IU5SEK)

Reintroduce il fallback "trasmissione senza fix" in modo che trasmetta davvero, e corregge due
difetti preesistenti trovati durante la verifica. Compila con Pico SDK 2.1.1 senza nuovi avvisi
(113 KB su 256 KB). Le prove su PC sono due suite: `test/run_all.sh`.

## Fallback senza fix

**Cosa fa**
- Dopo 3 ore senza fix (`FALLBACK_NOFIX_MIN`, 180) lo scheduler continua a trasmettere a ogni slot
  usando l'**ultima posizione valida**. Se dall'accensione non c'è mai stata una posizione, usa Vinci (JN53LS).
- Il controllo dei quadranti vietati vale anche in fallback.
- Il pacchetto è marcato: bit "GPS valido" = 0 e velocità = 0.
  **Attenzione**: nel codice c'era la nota che il sito Traquito non mostra il locator a 6 caratteri
  quando quel bit è 0. In fallback la posizione è vecchia, quindi segnalarlo è corretto; se preferisci
  tenerlo sempre a 1, è la riga `gpsValidNum` in `WSPRbeaconCreatePacket`.
- Il LED resta su "nessun fix". Il comando **G** mostra lo stato del fallback e dell'orologio interno.

**Come ottiene l'orario (il punto delicato)**
Lo slot WSPR parte al secondo 0 di un minuto pari. Senza fix il GPS non dà un orario affidabile, e viene
spento a ogni trasmissione, quindi si usa un orologio interno:
- a ogni frase GGA con orario valido si memorizzano l'orario UTC e l'istante di arrivo; poi si estrapola con il timer del processore;
- con un fix valido si risincronizza ogni secondo;
- senza fix, un orario GPS è accettato solo se coincide entro ±1 s con quello interno;
- l'orologio vale al massimo **6 ore** dall'ultima sincronizzazione (`FALLBACK_CLOCK_MAX_H`): un quarzo da
  30 ppm deriva di circa 0,65 s in 6 ore. Oltre, il fallback **tace** invece di trasmettere in slot sbagliati;
- **dopo un riavvio senza fix l'orologio non è sincronizzato**: il fallback aspetta un fix (la rev.3 voleva
  trasmettere subito, ma senza orario affidabile non si può). `-DFALLBACK_TRUST_GPS_TIME_AT_BOOT=1`
  accetta anche un orario GPS senza fix dopo il riavvio: va bene solo se il tuo modulo lo fornisce in modo affidabile.

**Opzioni di compilazione** (esempio: `CFLAGS="-DFALLBACK_NOFIX_MIN=10" cmake ..`).
Passale con la variabile d'ambiente `CFLAGS`, **non** con `-DCMAKE_C_FLAGS=...`: quest'ultima sostituisce i parametri del processore dell'SDK e la compilazione fallisce ("selected processor does not support ... PRIMASK").
Compila il banco in una cartella separata, ad esempio `CFLAGS="-DFALLBACK_NOFIX_MIN=10" cmake -S . -B ~/build_banco && cmake --build ~/build_banco -j4`.

| Opzione | Predefinito | Uso |
|---|---|---|
| `JAWBONE_FALLBACK_TX` | 1 | 0 disattiva tutto il fallback |
| `FALLBACK_NOFIX_MIN` | 180 | minuti senza fix; 10 per provare sul banco |
| `FALLBACK_CLOCK_MAX_H` | 6 | ore massime senza risincronizzazione |
| `FALLBACK_TRUST_GPS_TIME_AT_BOOT` | 0 | accetta l'orario GPS senza fix dopo un riavvio |

**Differenze rispetto alla rev.3**: al riavvio non si forza più "3 ore senza fix" (a banco avrebbe
trasmesso a ogni accensione e stampava un messaggio falso); il tempo senza fix si accumula solo mentre l'unità è accesa.

## Modifiche per file
- `GPStime.c`: il parser GGA (che gira nell'interrupt) pubblica orario in secondi, istante di arrivo e validità del campo,
  con un contatore di sequenza (sequence lock) per far leggere al loop principale valori coerenti. Un campo orario
  vuoto o malformato non viene usato.
- `defines.h`: nuovi campi, prototipi e opzioni.
- `WSPRbeacon.c`: orario di slot da `get_slot_time()`, ingresso nel fallback negli stati 30 e 40, marcatura del pacchetto.
- `main.c`: orologio interno, attivazione, stato nel comando G.

## Difetti preesistenti corretti
1. **Il primo invio dopo ogni accensione non controllava i quadranti vietati.** Il controllo era solo nello stato 50;
   il percorso 30→35→60 lo saltava. Nella simulazione, senza il controllo il primo invio parte anche da Kyiv.
2. **Buffer troppo piccolo**: `char ten_char_grid[10]` con `snprintf(..., 11, ...)` scriveva un byte oltre l'array,
   in due funzioni. Scoperto eseguendo il codice reale con la libreria di controllo dei buffer. Ora `[11]`.

## Prove su PC (`test/run_all.sh`)
- **Guardia e fallback** (47 verifiche): flash simulata, orologio, soglie, scadenza, orario GPS incoerente,
  riavvio, giro di mezzanotte, lettura coerente.
- **Percorso completo** (14 verifiche): il codice reale di `main.c`, dello scheduler e di `utilities.c` (estratto da
  `test/extract_for_sim.py`, senza copie a mano) con un GPS simulato. Verifica che le trasmissioni partano a un
  minuto con ultima cifra 0 e secondo 0 UTC, che il fallback non parta prima di 3 ore, che si fermi quando l'orologio
  scade e quando torna il fix, e che i quadranti vietati blocchino anche il primo invio e il fallback.
- Per verificare che le prove non passino a vuoto sono stati introdotti di proposito 16 guasti, uno alla volta:
  14 rilevati; 2 non rilevati sono equivalenti (condizioni ridondanti che fanno solo da difesa in più).

## Da verificare sull'hardware prima del lancio
1. **Banco**: compila con `-DFALLBACK_NOFIX_MIN=10`, aspetta un fix, poi copri o scollega l'antenna. Dopo 10 minuti il comando **G**
   deve mostrare "Fallback ATTIVO" e a console comparire "TX fallback". Controlla che la trasmissione sia decodificata e che il DT
   in WSJT-X o su wsprnet sia entro ±1 s.
2. **Deriva dell'orologio**: lascia il fallback attivo qualche ora e guarda il DT dei decodificati. Se supera ±1 s,
   riduci `FALLBACK_CLOCK_MAX_H`. A quota il freddo può spostare il quarzo di decine di ppm: 6 ore è prudente, non garantito.
3. **Il tuo modulo GPS**: verifica se fornisce l'orario senza fix (il comando **G** mostra se l'orologio viene risincronizzato).
4. **Telemetria**: controlla come viene mostrato il pacchetto di fallback (GPS non valido, locator a 4 caratteri).
5. Come per la rev.4: comando **G**, comando **W** con il menu aperto durante il funzionamento, 20 minuti di trasmissioni regolari.

## Limiti noti
- Se il GPS non risponde sulla seriale lo scheduler resta in attesa (stato 20): niente trasmissioni, come prima.
- In fallback l'altitudine trasmessa è l'ultima nota.
- In fallback il ciclo continua: il GPS viene riacceso a ogni giro e la batteria si consuma come in volo.
