# Prompt per Claude Code sul tpad — BlueBoat sulla Pi + GPS RTK vero

Questo file è il passaggio di consegne da linus. L'obiettivo 1 (la barca) è fatto e provato **su linus**;
mancano la Pi vera e tutto l'obiettivo 2 (il GNSS). Sul tpad ci sono la Pi da banco e il ricevitore, quindi da
qui si finisce.

## Da dove partire

```bash
cd ~/code/ws/underwater           # o dove sta il checkout sul tpad
git fetch origin
git switch blueboat               # già su origin, 4 commit sopra main
git log --oneline -4
pytest -q --ignore=tests/gpu --ignore=tests/isaac    # atteso: 676 passati, 3 skip
```

`origin/main` è stato portato a `91a6e0d` (contiene l'HIL). Il branch `blueboat` parte da lì.
**Non** fare push su `main` da qui e non fare merge senza il mio ok.

## Cosa c'è già (fatto e verificato su linus il 2026-12-21)

| Commit | Cosa |
|---|---|
| `6135956` | `deploy/hil/pi/sitl_fetch.py --vehicle sub\|rover`: i binari SITL ufficiali 4.7.2 di ArduSub e ArduRover (stesso commit `fb773567`), quattro sha256 fissati, cache `~/.cache/uw/ardupilot/<veicolo>/...` |
| `8e774fa` | `vehicle.geo`: la fisica manda `latitude/longitude/altitude` in ogni frame JSON e `SIM_JSON` prende il **primo** frame come home. Senza `geo` la risposta è byte per byte quella di prima (test) |
| `9da6b81` | `vehicles/blueboat/vehicle.yaml` + `README.md` (valore → fonte), `deploy/hil/pi/blueboat.parm`, preset `sim/config/pool/presets/vehicle/blueboat.yaml`, i params ufficiali vendorizzati in `robot/blueboat/ardurover/params/` |
| `7742c9f` | `uw hil --vehicle rov\|boat`, tabella `VEHICLES` in `uw/hil.py`, scambio dell'eeprom sulla Pi, `sim/tools/boat_smoke.py` |

Leggi `docs/BLUEBOAT.md` prima di toccare qualsiasi cosa: c'è l'architettura, il modello e le tre trappole
trovate guidando la barca davvero.

**Senza `--vehicle` tutto è il BlueROV di prima**: stessi file, stesso argv del SITL locale, stessa cartella
dell'eeprom, golden della dinamica invariati. Questa proprietà va mantenuta.

### Prova rapida che tutto funziona ancora, su una macchina sola

```bash
python -m uw hil local up   --vehicle boat     # ArduRover SITL x86 + fisica (preset blueboat)
python3 sim/tools/boat_smoke.py --url udpin:0.0.0.0:14570 --simctl 127.0.0.1:9032
python -m uw hil local down --vehicle boat
```

Atteso: 12 controlli su 13. Il tredicesimo che può fallire è "throttle ahead" se la barca curva più di 40°: è
ArduRover che mappa il gas sui due lati del trim, non un bug (vedi `docs/BLUEBOAT.md`).

## Fase 3 — la barca sulla Pi (prima cosa da fare qui)

Su linus la Pi non era collegata (`enp5s0` DOWN, `ping 192.168.2.2` 100 % perso), quindi questa fase è provata
solo in `--dry-run` contro la fakepi. Ogni passo stampa cosa cambia e chiede conferma; `--dry-run` non manda
niente.

```bash
python -m uw hil pi status --target hil-pi                      # leggi prima: scheda, firmware, frame, heartbeat
python -m uw hil pi setup  --target hil-pi --vehicle boat --dry-run
python -m uw hil pi setup  --target hil-pi --vehicle boat       # firmware ArduRover, frame JSON, scheda SITL, eeprom
python -m uw hil pi params --target hil-pi --vehicle boat       # deploy/hil/pi/blueboat.parm nell'eeprom del SITL
python -m uw hil pi up     --target hil-pi --vehicle boat       # fisica qui, relay sulla Pi
python -m uw hil pi fly    --target hil-pi --vehicle boat       # boat_smoke.py attraverso BlueOS
python -m uw hil pi down   --target hil-pi --vehicle boat
```

Da verificare sulla Pi, in quest'ordine:

1. il binario **armhf** parte davvero (è statico, segmenti `LOAD` allineati a 0x10000, quindi dovrebbe girare
   con le pagine da 16K della Pi 5, ma non è mai stato eseguito lì);
2. l'heartbeat dice `MAV_TYPE` 10 o 11 (`require_sitl` si ferma da solo se è l'altro veicolo);
3. in Cockpit la mappa è **sul banco** e non in Brasile: è la prova che `vehicle.geo` arriva fino in fondo;
4. **andata e ritorno**: BlueROV → BlueBoat → BlueROV, con un dump dei parametri del ROV prima e dopo e un
   confronto automatico, e `uw hil pi fly` (senza opzioni) che passa ancora. L'eeprom di ciascuno è tenuto come
   `eeprom.<veicolo>.bin`: niente deve andare perso;
5. le statistiche del link con la barca a 400 Hz, da confrontare con quelle del ROV del 2026-12-01
   (`uw hil pi measure`).

Se il SITL armhf non parte o BlueOS rifiuta il firmware, **fermati e dimmelo**: non aggirare BlueOS e non toccare
`blueos-core` o `blueos-bootstrap`.

## Fasi 4-6 — il GPS RTK, tutte da fare

Su linus il F9P non era collegato (`/dev/serial/by-id/` non esiste, nessun u-blox in `lsusb`), quindi **non ho
scritto una riga di codice GNSS**: va scritto qui, dove il ricevitore c'è, e provato subito.

Il piano approvato è in `~/.claude/plans/generic-meandering-bear-*.md` su linus (fasi 4, 5, 6 e l'ordine dei
commit 8-12). In sintesi, e nell'ordine:

1. **`uw gnss` su linus/tpad, senza Pi.** `~/code/proj/gnss_lab` (1548 righe, non è un repo git) si **importa**,
   non si sposta: `gnsslab/{receiver,ntrip,stats,geo,sim}.py` → `vehicles/common/gnss/`, `live.py` → `uw/gnss.py`
   (`uw gnss live|analyze|mounts|bridge`, una riga in `uw/launcher.py` `HOST`), `analyze.py` e matplotlib **solo**
   lì (non entrano nell'immagine della Pi), `web/index.html` → `vehicles/common/gnss/web/`, `tools/fake_caster.py`
   → `sim/tools/fake_caster.py`, `config.toml` → `deploy/hil/gnss/gnss.example` + `gnss.local` (gitignored).
2. **Il bug di avvio** di `live.py:main()`: la cartella di sessione e il ricevitore partono **prima** del
   `ThreadingHTTPServer`, e l'`OSError` della porta occupata non è gestito, per questo `logs/20261219_132902` ha
   `raw.ubx` a 0 byte. La porta HTTP si apre per prima; la seriale si apre in esclusiva (`exclusive=True`).
3. **Metriche nuove**: età delle correzioni (NAV-PVT), base e distanza (NAV-RELPOSNED), antenna e disturbi
   (MON-RF), tempo al primo fix / float / fixed, percentuale per stato, perdite del fixed, e il confronto della
   catena UBX grezzo vs `GPS_RAW_INT` vs `GLOBAL_POSITION_INT` in cm e ms.
4. **Il ponte `GPS_INPUT`** (`vehicles/common/gnss/bridge.py`, pymavlink): `gps_id 0`, 5 Hz, `fix_type` 3/4/5
   float e 6 fixed, velocità NED, accuratezze, settimana e millisecondi GPS, quota s.l.m. **Un solo processo**
   tiene la porta USB: ricevitore, NTRIP, log e ponte insieme.
5. **L'estensione `uw.gnss` sulla Pi**, separata da `uw.rov`: `Dockerfile.gnss`, `gnss_start.sh`, spec in
   `robot/blueboat/blueos/extensions/uw_gnss.json` (rete host, **senza** CpuQuota, `Devices` sul nodo ttyACM +
   `DeviceCgroupRules: ["c 166:* rmw"]`, bind di `/dev/serial/by-id`, cartella persistente). Dipendenze
   `pyserial`, `pyubx2`, `pymavlink` nel suo venv, niente matplotlib. Il ponte **rifiuta di partire se la scheda
   attiva non è SITL**, salvo override esplicito.
6. **Due profili**, scelti dal comando e mai mescolati: `sim` (GPS simulato dal SITL, barca su linus via relay) e
   `gnss` (F9P vero con `GPS1_TYPE 14`, barca **ferma** alle coordinate dell'antenna, calcolata sulla Pi).
7. Le sei prove dell'elenco originale, ognuna con un comando, un log e un report, e `docs/GNSS.md`.

### Regole che valgono ancora, non negoziabili

- **Credenziali NTRIP: non chiederle in chat, non stamparle, non metterle in git né nei log.** Si crea il file
  `.example`, le vere le mette lui in `.local` (già gitignored).
- **Niente parametri fisici inventati**: valore + fonte, oppure `null` + `# TODO`, come vuole
  `vehicles/README.md`.
- Dati dell'hardware (porta, rate, posizione dell'antenna, coordinate del banco, caster, canali dei motori) nei
  file di configurazione, non nel codice.
- Dipendenze nuove oltre a `pyserial`, `pyubx2`, `pymavlink`: chiedere.
- Sulla Pi ogni azione che modifica qualcosa va **mostrata e confermata** (`uw/blueos.py` lo fa già).
- Niente push su `main`, niente merge, niente force-push senza il suo ok.
- Il BlueROV deve continuare a funzionare identico.

## Cose aperte, piccole

- La `vehicle.geo` del preset `blueboat` è un **segnaposto**: il centro di Torino (45.0703, 7.6869, 239 m), lo
  stesso `HOME_LOC` che usa già la piscina. Va sostituito con la media dei primi fix del F9P sul banco, appena
  ci sono.
- `t200.voltage_exponent` è `null` (`# TODO`): la curva PWM → spinta dell'M200 è pubblicata solo come immagine.
- `x` e `z` dei motori restano `GUESS`: il CAD pubblico della barca non contiene i motori (assieme separato
  `M200_BB120`); la `y` (0,59 m) è misurata sull'STL ufficiale ed è l'unica che conta per l'imbardata.
- Il rollio del catamarano è scritto come `r_b` **equivalente** (−0,8517 m) che riproduce i 220,5 N·m/rad di
  ASTRA: non è una quota geometrica, e la stessa rigidezza finisce nel beccheggio. Limite accettato e scritto in
  `vehicles/blueboat/README.md`.

## Da proporre alla fine, non da fare

La barca in Isaac (ASTRA usa Isaac Sim 5.1 come noi: verificare se modello 3D e codice sono pubblici e con che
licenza), la barca vera, e la rotta da doppia antenna.
