# BlueBoat: la barca come secondo veicolo dell'HIL

L'HIL sulla Pi 5 da banco (`docs/HIL_PI.md`) nasce per il BlueROV2 Heavy. Questo documento è quello che cambia
per far volare **la stessa catena** con un BlueBoat: BlueOS 1.4.7 con la scheda SITL, ArduRover invece di ArduSub,
il nostro relay, e la fisica della barca su linus. Il BlueROV resta identico: senza `--vehicle` ogni comando è
ancora il suo.

## Architettura

```
linus 192.168.2.1                                      Pi 5 192.168.2.2 (BlueOS 1.4.7, scheda SITL, frame JSON)
 vehicles.common.physics_proc                            blueos-core: ardupilot_sitl 4.7.2 (ArduRover) --model JSON
   --preset blueboat --preset hil_pi                        │ UDP servo ──► 127.0.0.1:9002
   (Fossen 400 Hz, surface_model, 2 x M200)             estensione uw.rov (rete host, kraken)
   bind 192.168.2.1:9002  ◄─── servo ───────────────       uw_json_relay.py (solo con `uw hil pi up`)
                          ──── JSON di stato ───────►
                               + latitude/longitude/altitude     Cockpit ─► http://192.168.2.2 (mappa sul banco)
```

Tre sole differenze rispetto al ROV, tutte necessarie:

1. **Il binario è un altro.** ArduRover 4.7.2 è lo *stesso commit* di ArduSub 4.7.2 (`fb773567`, da
   `git-version.txt` di entrambi). `deploy/hil/pi/sitl_fetch.py --vehicle rover` scarica il binario ufficiale e ne
   verifica lo sha256. BlueOS tiene **una sola casella** di firmware per piattaforma
   (`FirmwareManagement.firmware_path`), quindi i due veicoli non possono convivere: si passa dall'uno all'altro.
2. **Il parametro `eeprom.bin` è uno solo.** `uw hil pi setup --vehicle X` mette da parte l'eeprom del veicolo che
   c'era come `eeprom.<veicolo>.bin` e rimette quello di X, se ha già volato lì. Niente viene cancellato, e senza
   marcatore (la prima volta) l'eeprom che c'è è per definizione quello del BlueROV, quindi `--vehicle rov` non
   tocca niente.
3. **ArduRover vuole una posizione.** Senza GPS non arma. BlueOS avvia il SITL con `--home -27.563,-48.459` fisso,
   in Brasile, e non si può cambiare senza toccare `blueos-core`. La via d'uscita è nel backend JSON stesso: se la
   fisica manda anche `latitude`, `longitude` e `altitude`, `SIM_JSON` prende la posizione del **primo frame** come
   home (`SIM_JSON.cpp` 4.7.2, righe 387-404) e ignora `--home`. È la chiave `vehicle.geo` di
   `sim/config/pool/pool.yaml`, che il preset `blueboat` riempie. Verificato con il SITL vero: con
   `geo = 45.0703, 7.6869, 239.0`, `GLOBAL_POSITION_INT`, `GPS_RAW_INT` e `HOME_POSITION` leggono tutti
   45.0702998, 7.6869001, con un errore costante di ~2 cm (la quantizzazione a 1e-7 gradi di ArduPilot).

Senza tutti e tre i campi `SIM_JSON` li ignora in silenzio e la barca resta in Brasile: per questo una `geo`
riempita a metà viene rifiutata (`physics_proc.geo_from_config`).

## Il modello della barca

`vehicles/blueboat/vehicle.yaml`, con la provenienza di ogni valore accanto al valore e i limiti noti in
`vehicles/blueboat/README.md`. In breve: identificazione di ASTRA (arXiv 2611.21789) per surge, imbardata, inerzie
e rigidezza di rollio; lo sway dall'identificazione di arXiv 2610.12202, marcato come altra barca; spinta
40,2 N avanti e 25,1 N indietro dagli 8,2 kgf di catalogo e da `MOT_THST_ASYM 1.6`; interasse dei motori 0,59 m e
altezza dello scafo 0,40 m misurati sull'STL ufficiale. Massa aggiunta a zero apposta (i 26,4 kg la contengono
già); heave, rollio e beccheggio non identificati da nessuno e marcati `GUESS`.

**Il verso dei motori.** `SERVO3_REVERSED 1` non si scrive come asse negativo. La curva dell'M200 è asimmetrica,
quindi un comando negativo prende il massimo in retromarcia per un motore che in realtà spinge in avanti: tutto
avanti darebbe 65,3 N di surge invece di 80,4 e 4,45 N·m di imbardata inventata. Il flag `reversed: true` dice
invece che l'autopilota specchia quell'uscita attorno al trim e la fisica la rispecchia
(`dynamics.Params.pwm_of_outputs`). Un impulso assente resta assente: specchiare uno 0 sarebbe tutto avanti.

## Comandi

Tutto il banco con un comando (simulazione, dashboard GNSS con il ricevitore sulla Pi, le due pagine nel browser):
`deploy/hil/avvia.sh`, poi `deploy/hil/avvia.sh stop`.

```bash
# su linus, senza Pi: SITL x86 + fisica
python3 -m vehicles.common.physics_proc --preset blueboat     # oppure lo avvia `uw hil local up`
python -m uw hil local up   --vehicle boat
python3 sim/tools/boat_smoke.py --url udpin:0.0.0.0:14570 --simctl 127.0.0.1:9032
python -m uw hil local down --vehicle boat

# sulla Pi (ogni modifica stampata e chiesta; --dry-run non manda niente)
python -m uw hil pi setup  --target hil-pi --vehicle boat     # firmware ArduRover, frame JSON, scheda SITL, eeprom
python -m uw hil pi params --target hil-pi --vehicle boat     # deploy/hil/pi/blueboat.parm nell'eeprom del SITL
python -m uw hil pi up     --target hil-pi --vehicle boat     # fisica qui (preset blueboat), relay sulla Pi
python -m uw hil pi fly    --target hil-pi --vehicle boat     # sim/tools/boat_smoke.py attraverso BlueOS
python -m uw hil pi down   --target hil-pi --vehicle boat
```

Ritorno al ROV: `uw hil pi setup --target hil-pi` (senza opzioni) rimette ArduSub e l'eeprom del BlueROV.

**Il punto attorno a cui si specchia è il trim, non il neutro.** `SERVO1_TRIM` e `SERVO3_TRIM` sono 1510, mentre
il neutro dell'M200 è 1500. ArduRover mappa il gas sui due lati del trim, quindi a gas avanti le due uscite sono
1728 µs a dritta e 1281 a sinistra (misurato il 2026-12-21): specchiate attorno a 1510 tornano 1728 e 1739, cioè
il 5 % di squilibrio, e la barca descrive una curva larga (9,3 m avanti con 29° di rotazione, raggio ~18 m).
Specchiando attorno a 1500 lo squilibrio sarebbe dalla parte opposta e più grande. È `t200.pwm_trim_us`.

**Armare con le leve zitte.** ArduRover trasforma un `MANUAL_CONTROL` in un override dell'RC, e il controllo
pre-arm legge allora il canale del gas come non neutro: *"Arm: Throttle (RC3) is not neutral"*. Mentre si chiede
di armare non si manda nessun `MANUAL_CONTROL` (`boat_smoke.quiet`), e le leve a zero vanno bene subito dopo.

**Il SITL di ArduRover muore se chi lo ha avviato se ne va.** Applica i `--defaults` e si riavvia da solo un paio
di volte; quella nuova incarnazione muore insieme al processo che l'ha lanciata, qualunque cosa si aspetti (con e
senza `-w`). Per questo `uw hil local up --vehicle boat` lo avvia con `setsid --fork` e poi ne rilegge il pid da
`/proc`. Sulla Pi non è un problema: lì lo avvia BlueOS.

`boat_smoke.py` guida la barca come un pilota e controlla, in ordine: la rotta stimata contro quella simulata; i
parametri del frame e dei due motori; un fix 3D e un EKF pronto; l'arm in MANUAL; gas avanti e indietro; il timone
che gira dalla parte giusta e sul posto; che resti dritta e a galla; che HOLD la fermi; che in GUIDED arrivi a un
punto a 10 m e ci si fermi; il disarm. Gli assi di `MANUAL_CONTROL` sono quelli di ArduRover
(`Rover/GCS_MAVLink_Rover.cpp`): `y` timone, `z` gas, **neutro 0** e non 500 come in ArduSub.

## Da fare

- La `vehicle.geo` del preset è un segnaposto (il centro di Torino, come `HOME_LOC` della piscina): va sostituita
  con la media dei primi fix del F9P vero sul banco.
- `t200.voltage_exponent` è `null`: la curva PWM → spinta dell'M200 è pubblicata solo come immagine.
- `x` e `z` dei motori restano `GUESS` finché Blue Robotics non pubblica l'assieme `M200_BB120`.
- La barca in Isaac (ASTRA usa Isaac Sim 5.1 come noi: da verificare se modello e codice sono pubblici, e con che
  licenza), la barca vera, e la rotta da doppia antenna.
