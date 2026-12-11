# JAWBONEARNO – revisione 4 (IU5SEK)

> **Aggiornamento rev.5**: il fallback "senza fix" descritto come tolto più sotto è stato reintrodotto e reso funzionante; vedi [MODIFICHE_rev5.md](MODIFICHE_rev5.md).


Correzioni alla guardia missione (rev.3 dell'8/12/2026) e alla lista dei quadranti in cui
la trasmissione è vietata. Firmware compilato con Pico SDK 2.1.1 e pico-extras sdk-2.1.1:
nessun errore e nessun avviso nelle parti modificate. Dimensione del programma: 111 KB su
256 KB disponibili.

## Guardia missione (`main.c`)

| # | Problema nella rev.3 | Correzione |
|---|---|---|
| 1 | Copia dello stato in `watchdog_hw->scratch[3..7]`. I registri 4–7 sono riservati al bootrom, e `watchdog_enable()` dell'SDK scrive `scratch[4]`. Dopo ogni reset da watchdog l'ancora veniva letta corrotta e i 2 giorni di fermo ripartivano da zero. | Lo stato vive solo in flash. Si perdono al massimo 60 s di tempo accumulato. |
| 2 | Bastava un solo fix ≥ 7000 m per armare la guardia: un dato GPS errato al banco poteva portare alla cancellazione di un'unità mai lanciata. | Quota confermata solo dopo **10 minuti continui** sopra 7000 m con **almeno 5 satelliti**. |
| 3 | Distanza in longitudine calcolata con un fattore fisso di 0,7. | Ora si usa `cos(latitudine)`, corretto a qualunque latitudine di atterraggio. |
| 4 | Scrittura periodica anche durante la trasmissione: ogni 16 scritture la cancellazione di un settore ferma gli interrupt per 45–400 ms (simbolo WSPR accorciato, byte del GPS persi). | La scrittura periodica viene rimandata finché è in corso una trasmissione (`WSPRbeaconIsTransmitting()`). I cambi di stato restano immediati. |
| 5 | Cancellazione totale con l'oscillatore ancora acceso. | Prima della cancellazione si fermano l'interrupt dei simboli, l'oscillatore e il GPS. |
| 6 | Fallback "trasmissione con l'ultima posizione dopo 3 h senza fix": `g_fallback_tx_ok` non veniva mai letto e lo scheduler trasmette solo con un fix valido. Inoltre a ogni avvio il contatore veniva forzato a 3 h. | Il fallback è stato tolto. Resta memorizzata l'ultima posizione valida, visibile con il comando G. Una trasmissione senza fix richiede un orario affidabile e va progettata a parte. |
| 7 | Nessun modo di vedere o azzerare lo stato. | **Comando G** nel menu: mostra lo stato e chiede conferma (tasto Y) per azzerarlo. Da usare prima di ogni lancio. |

Il formato del record in flash non è cambiato: un tracker con la rev.3 conserva il proprio
stato dopo l'aggiornamento. Il bit 3 (vecchio flag del fallback) viene ignorato.

## Altre correzioni

- **Comando W** (cancellazione del log): restava dentro una disabilitazione esterna degli
  interrupt e non aggiornava il watchdog. Dal menu aperto durante il funzionamento, il
  reset da 5 s interrompeva la cancellazione (256 settori, circa 11 s) e la USB restava
  bloccata. Ora gli interrupt vengono riattivati e il watchdog aggiornato tra un settore e
  l'altro, e un punto a schermo segnala l'avanzamento.
- **Controllo della dimensione del programma all'avvio**: se il codice supera i 256 KB
  invaderebbe la NVRAM. In quel caso il firmware si ferma con un messaggio e non scrive in
  flash.

## Quadranti vietati (`utilities.c`, `tools/genera_quadranti_vietati.py`)

La lista di luglio era composta da rettangoli e bloccava la trasmissione anche su Svezia,
Finlandia, Paesi baltici, Polonia, Ungheria, Romania, Moldavia, Bulgaria, Serbia, Bosnia,
Albania, Macedonia del Nord, Turchia, Bielorussia, Georgia, Armenia e Azerbaigian.

La nuova lista è **generata** dai confini reali dei paesi (Natural Earth, 1:50m) con una
regola esplicita: un quadrante è vietato se i paesi vietati coprono almeno la metà delle
sue terre emerse e almeno il 5% della sua superficie. La Russia è considerata solo a ovest
di 60°E. Il risultato passa da 1577 a 841 quadranti.

| Verifica | Esito |
|---|---|
| Kyiv, Kharkiv, Odesa, Lviv, Sebastopoli, Mosca, San Pietroburgo, Kaliningrad, Teheran, Kabul, Islamabad, Karachi, Caracas, Sana'a, Pyongyang, Khartoum, Yangon, Beirut, Gaza, Tel Aviv, Gerusalemme, Kinshasa, Goma | bloccate |
| Stoccolma, Helsinki, Tallinn, Riga, Vilnius, Varsavia, Cracovia, Danzica, Budapest, Bucarest, Chișinău, Sofia, Belgrado, Sarajevo, Tirana, Skopje, Istanbul, Tbilisi, Erevan, Baku, Minsk | libere |

Limite noto: Amman resta bloccata, perché si trova nello stesso quadrante (KM71) di
Gerusalemme e Gaza. Con quadranti di 2°×1° non si possono separare.

Per cambiare paesi o regola, modifica lo script e rigenera la lista:

    curl -LO https://raw.githubusercontent.com/nvkelso/natural-earth-vector/master/geojson/ne_50m_admin_0_countries.geojson
    python3 tools/genera_quadranti_vietati.py ne_50m_admin_0_countries.geojson > quadranti.c

Poi sostituisci in `utilities.c` il blocco `forbidden_grids`.

## Prove su PC

    test/run_test.sh

Lo script estrae la guardia da `main.c` e la esegue con una flash simulata. Copre 27
verifiche:

- volo con conferma della quota;
- glitch di quota e fix con pochi satelliti;
- atterraggio, riavvio a metà del fermo e cancellazione dopo 48 h, con oscillatore e GPS spenti;
- correzione con `cos(lat)` a 60°N;
- record interrotto a metà scrittura;
- compatibilità con i record della rev.3;
- rinvio delle scritture durante la trasmissione;
- giro completo dell'anello di record;
- azzeramento con il comando G.

## Da verificare sull'hardware prima del lancio

1. Il comando **G** mostra lo stato e l'azzeramento con Y funziona.
2. Il comando **W** completa la cancellazione anche aprendo il menu durante il funzionamento.
3. Dopo almeno 20 minuti di funzionamento le trasmissioni vengono decodificate regolarmente (wsprnet o wsprtv).
4. All'avvio non compare il messaggio di programma oltre i 256 KB.
5. Prima del lancio: comando **G**, poi azzeramento.
