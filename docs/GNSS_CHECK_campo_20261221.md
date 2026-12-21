# GNSS check: problemi trovati in campo il 21/12/2026

Branch gnss-check, commit e5989e6, ZED-F9P HPG 1.51 (PROTVER 27.50) sul Pi 5, letto dal tpad.
Nessuna modifica al codice sul tpad.

## 1. UART1 satura e il ricevitore scarta i messaggi grossi su USB (blocca la prova)

- Comando: `./gnss_check.sh static --point P1 --quick --height 0.50 --port <ponte>`
- Output: `[ NO ] doppia banda: 0 satelliti su 0 con due bande`
- Sessione: ~/data/gnss/20261221_155902_P1 (in raw.ubx mancano NAV-SIG, NAV-SAT, RXM-RAWX)
- La configurazione era confermata (NAV_SIG_USB=5, NAV_SAT_USB=5, RXM_RAWX_USB=1, CFG_RATE_MEAS=200).
- Stesso risultato leggendo /dev/ttyACM0 direttamente sul Pi.
- MON-COMMS: mem=1, alloc=1; porta 0x0100 (UART1) txUsage 99 %, txPeakUsage 100 %.
- UART1: baud 38400, OUTPROT_NMEA=1, OUTPROT_UBX=1 (non toccati da f9p_settings).
- Rimedio usato a mano, solo in RAM: CFG_UART1OUTPROT_NMEA=0 e CFG_UART1OUTPROT_UBX=0.
  Dopo: mem=0, alloc=0 e tutti i messaggi presenti, anche dopo i CFG-RST di S3.
- Da fare: `f9p_settings` (vehicles/common/gnss/receiver.py) deve spegnere l'uscita UART1,
  e il doctor dovrebbe segnalare gli errori di memoria di MON-COMMS invece di "0 satelliti".
  La stessa configurazione e' usata da `uw gnss live`, da controllare.
- Va rifatto a ogni riaccensione del ricevitore.

## 2. `gnss check` non ha `--target`

Il ricevitore sul Pi non si puo' leggere senza un ponte esterno (sim/tools/gnss_pi_bridge.py,
`python3 sim/tools/gnss_pi_bridge.py <repo> <link>`, poi `--port <link>`). `uw gnss live` ha gia' `--target`.

## 3. Report (sessione ~/data/gnss/20261221_162728_P2/report.html)

- Carta del cielo: le etichette mostrano G, B e S soltanto (es. G16 e G18 ripetuti):
  GPS, GLONASS e Galileo sembrano avere la stessa lettera.
- S4: "fixed tenuto per 59 s, errore massimo 72.2 cm" si legge come errore con fixed.
  Da pos.csv: con fixed dichiarato il massimo e' 1.6 cm; l'errore grande arriva quando il fixed cade.
- "orientamento None°" quando l'azimut dell'antenna non e' dato.
- Grafico nel tempo: ci sono le etichette S2 e S4, manca S3.

## 4. Minori

- Senza terminale `static` stampa una riga di avanzamento al secondo.
- L'antenna risulta sempre 'unknown'.

## Risultati

Le soglie in `check.yaml` sono proposte non ancora confermate.
I dati delle sessioni (con le coordinate) non sono in git: stanno in `~/data/gnss/` sul tpad.

| Sessione 20261221_... | Prova | Esito |
|---|---|---|
| 153435_SIM_sim | simulazione | ok |
| 155503_doctor | doctor | fallito per un difetto del ponte, poi corretto |
| 155526_doctor | doctor | ok, segnale debole |
| 155902_P1 | rapida | non partita: problema 1 |
| 160538_P1 | rapida | mai fixed, segnale debole (L1 23-29 dBHz, 14-15 satelliti) |
| 162150_doctor | doctor, altro posto | ok (L1 36-41 dBHz, 29 satelliti) |
| 162306_P2 | rapida | fixed, 3 riavvii su 3 |
| 162728_P2 | completa | sotto |

Sessione 162728_P2 (antenna 0.80 m):

- Ripetibilita' OK: fixed 10 volte su 10 in 4-7 s, riavvio piu' lontano 0.5 cm.
- Precisione NON VALUTABILE: R95 orizzontale 0.9 cm (soglia 3 cm), 16 campioni indipendenti su almeno 20.
- Accuratezza NON VALUTABILE: il punto non e' in points.yaml.
- S4: fixed tenuto 59 s su 60 senza correzioni (errore massimo con fixed 1.6 cm), di nuovo fixed in circa 3 s.

Mancano: un secondo punto, altre 2 sessioni su P2 (una in un altro giorno), le coordinate note,
il codice sull'etichetta dell'antenna.

Analisi con grafici: [analisi_gnss_20261221/analisi.pdf](analisi_gnss_20261221/analisi.pdf).
