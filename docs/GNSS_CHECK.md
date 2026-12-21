# GNSS check: precisione, ripetibilità, accuratezza

## In campo

**Prima di uscire** (in casa, con la rete):

1. `deploy/hil/gnss/gnss.local`: `ntrip: {host: ..., mount: NRT, user: ..., password: ...}` (formato in
   `gnss.example`). `NRT` è la stazione singola, entro circa 15 km (spingnss.it, FAQ 17); oltre, `VRS`.
2. `./gnss_check.sh static --sim --quick`: scarica `pyubx2` e `pyserial` al primo uso. Servono anche
   `python3-numpy`, `python3-matplotlib`, `python3-yaml` e l'utente nel gruppo `dialout`.
3. Se hai i punti: `deploy/hil/gnss/points.yaml` (da `points.example.yaml`). Solo valori misurati.

**Sul posto:**

1. Antenna a cielo aperto, sul suo piano di massa, ferma, lontana da muri e auto. PC alimentato o carico,
   hotspot acceso. Chiudi la dashboard (`uw gnss live`) e u-center.
2. Misura l'altezza dell'antenna sul punto (il tool la chiede ogni volta).
3. `./gnss_check.sh doctor`: un minuto. Con un `NO` la prova non parte; sotto c'è cosa fare.
4. `./gnss_check.sh static --point P1 --quick`: 5 minuti, per vedere che il giro funziona.
5. `./gnss_check.sh static --point P1`: **al massimo circa 30 min** con `doctor`: S2 (12 min), S3 (10 riavvii,
   non oltre 13 min: se il fixed è lento ne fa meno e lo dice), S4 (3 min). `--with-autonomous` aggiunge S1
   (10 min senza correzioni). Non toccare l'antenna. Versione lunga, circa un'ora:
   `--check-config deploy/hil/gnss/check_long.yaml`.

**Campagna:** almeno 2 punti, 3 sessioni per punto a più di 3 ore l'una dall'altra, in giorni diversi. Alla fine
di ogni sessione il tool dice cosa manca.

- **S5, distanza nota:** due punti, distanza presa con metro rigido o distanziometro, in `points.yaml`
  (`distances:`), poi `compare` sulle loro sessioni.
- **S6, antenna girata:** due sessioni sullo stesso punto con `--antenna-azimuth 0` e `180`, poi `compare`.

## Dopo

```bash
./gnss_check.sh analyze ~/data/gnss/SESSIONE          # rifà il report, senza ricevitore
./gnss_check.sh compare SESSIONE1 SESSIONE2 ...       # report unico
```

In ogni cartella: `report.html`, `metrics.json`, `raw.ubx` (byte per byte), `rtcm.bin` + `rtcm.jsonl`,
`pos.csv`, `events.jsonl`, `manifest.json`. Le coordinate misurate stanno qui: non metterle in git.

## Come si legge il report

In cima tre verdetti, `OK` / `ATTENZIONE` / `NON VALUTABILE`, con le soglie di `deploy/hil/gnss/check.yaml`
(**proposte, da confermare**).

| Verdetto | Cosa dice | Cosa non dice |
|---|---|---|
| Precisione | quanto si sparpaglia il fixed attorno alla sua media (R95) | se la media è giusta |
| Ripetibilità | se dopo un riavvio si torna nello stesso punto; fixed falsi sospetti | errori comuni a tutti i riavvii |
| Accuratezza | media meno riferimento, con la sua incertezza | niente sotto l'incertezza del riferimento |

- **Campioni indipendenti:** a 5 Hz le righe sono molte più delle misure vere. Sotto 20 il verdetto non si dà.
- **0 fixed falsi su 10 non è 0 %:** l'intervallo al 95 % arriva al 31 %.
- **"Il ricevitore dice la verità?":** la scala è il fattore per cui moltiplicare `hAcc` prima di darlo
  all'EKF. Senza un riferimento certificato o rilevato è calcolata sulla media, quindi ottimistica.

## Limiti

- Le correzioni vengono da una sola rete: un errore della stazione non si vede.
- Il centro di fase dell'antenna è ignoto (`antenna_pco_sigma_m: null`) e non è nell'incertezza; S6 ne dà una
  parte.
- Incertezze di centramento e altezza: valori assunti in `check.yaml` (3 mm), da correggere.
- L'unica trasformazione di sistema è ITRF2014 -> ETRF2000 per la S1 (EUREF Technical Note 1). Un punto in un
  altro sistema non viene confrontato.
- Il riavvio di S3 (`CFG-RST`, solo GNSS) è controllato a ogni giro: se la soluzione resta RTK, la prova si
  ferma. Sul ricevitore vero non è ancora stato provato.
- La trasformazione, l'analisi e gli errori sono provati su dati simulati e su un log vero senza fix. Nessun log
  vero con fix è ancora nei test.
- PPK con RTKLIB: non incluso.

## Non ancora fatto

`./gnss_check.sh dynamic D1|D2|D3|D4` (braccio rotante, linea dritta, stop and go, giro chiuso): solo il
comando. Riferimento geometrico misurato a parte, fino a 3 m/s, velocità del ricevitore contro derivata della
posizione.
