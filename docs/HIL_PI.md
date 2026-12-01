# HIL sulla Raspberry Pi 5 da banco

Sulla Pi gira il software del ROV: BlueOS 1.4.7, ArduSub e la nostra estensione ROS 2. Dei pezzi veri manca solo la
Navigator: i sensori interni li simula il SITL di ArduSub, e la fisica del BlueROV2 Heavy gira su linus.

Il piano è in `~/.claude/plans/wondrous-cuddling-beacon-*.md`. Il branch è `hil-pi`, partito da `main` 6d4a4a2.

## Architettura

```
linus 192.168.2.1                                     Pi 5 192.168.2.2 (BlueOS 1.4.7, scheda SITL, frame JSON)
 vehicles.common.physics_proc --preset hil_pi           blueos-core: ardupilot_sitl 4.7.2 --model JSON
   (Python dell'host, Fossen 400 Hz, senza pacing)         │ UDP servo ──► 127.0.0.1:9002
   bind 192.168.2.1:9002  ◄─── servo ───────────────  estensione uw.rov (rete host, kraken)
                          ──── JSON di stato ───────►    uw_json_relay.py (solo con `uw hil pi up`)
                                                          rov_bringup: MAVROS tcp://127.0.0.1:5777 (sola lettura),
 Cockpit (app desktop) ─► http://192.168.2.2               foxglove_bridge :8765, rosbag MCAP "light"
 Foxglove ─► ws://192.168.2.2:8765
```

**Perché il SITL è quello di BlueOS e c'è un relay.** BlueOS 1.4.7 avvia il SITL con una riga fissa:
`--model <frame> --base-port 5760 --home …` (`core/services/ardupilot_manager/autopilot_manager.py`).

- Il frame è un enum che contiene `JSON`, ma non può contenere `JSON:<ip>`. Con `JSON`, ArduSub manda i pacchetti a
  `127.0.0.1:9002`.
- La 1.4.7 non ha la scheda "Manual", che c'è solo dalla 1.5 beta. Quindi un SITL nel nostro container non può
  entrare nel router di BlueOS: BlueOS terrebbe acceso il suo autopilota.
- Il relay, nella nostra estensione, inoltra i pacchetti a linus e rimanda ogni risposta alla porta da cui è partito
  il pacchetto. Misura anche il tempo di andata e ritorno di ogni frame.

**Il link JSON attraversa il cavo.** È il contrario di quello che dice `docs/ros_hil.md` §1 e §3.2, per scelta
(2026-11-30): sulla Pi ci deve essere il software vero. Conseguenze:

- ArduSub è in lockstep, cioè aspetta la risposta a ogni frame da 2,5 ms.
- Se si perde un pacchetto, ArduSub lo rimanda dopo **1 s** e intanto è fermo, MAVLink compreso.
- La fisica riconosce i reinvii e rimanda la risposta già calcolata, senza integrare due volte.

Il relay conta i reinvii, e `uw hil pi measure` li registra. Se il cavo non regge, il ripiego è far girare la
fisica sulla Pi, nell'estensione: il JSON resta su loopback e linus fa solo da GCS e da Isaac.

**La fisica non va a tempo, il SITL sì.** Con ArduSub 4.7.2 il SITL tiene da solo il tempo reale: 400 Hz, RTF 1.000
contro una fisica senza pacing. Se anche la fisica dormisse per stare a tempo, ogni andata e ritorno sul cavo
conterrebbe quella pausa, e il relay misurerebbe la pausa invece del link.

## File

| File | Cosa |
|---|---|
| `vehicles/common/physics_udp.py` | server JSON: `frame_count` (reinvii, riavvii del SITL, buchi), `stats()` |
| `vehicles/common/physics_proc.py` | processo della fisica; `--stats-json` per `uw hil` |
| `sim/config/pool/presets/hil/hil_pi.yaml` | preset: bind sul cavo, senza pacing, niente DVL/Nucleus, controllo su 9031 |
| `deploy/hil/pi/json_relay.py` | relay UDP (solo stdlib), nell'immagine come `/usr/local/bin/uw_json_relay.py` |
| `deploy/hil/pi/sitl_fetch.py` | binari SITL ufficiali 4.7.2 (x86_64, armhf) fissati per sha256 |
| `deploy/hil/pi/sitl.parm` | parametri del SITL: FRAME_CONFIG 2, servo 9/10, rumore del baro, EKF3 |
| `deploy/hil/pi/fakepi.sh`, `deploy/docker/hil_pi/compose.yaml` | la Pi finta su linus (docker-in-docker + BlueOS 1.4.7) |
| `deploy/docker/Dockerfile.rov`, `deploy/docker/rov_start.sh` | la nostra estensione: rov_bringup all'avvio, più il relay |
| `robot/bluerov2/blueos/extensions/uw_rov.json` | installazione in kraken: `uw-rov:pi`, rete host, 2 CPU, 2 GiB |
| `uw/hil.py`, `uw/blueos.py` | `uw hil pi …`, le API di BlueOS (ogni modifica stampata e chiesta) |
| `deploy/targets/hil-pi.example`, `fakepi.example` | la Pi vera e quella finta |

## Una volta sola per Pi

```bash
# linus: 192.168.2.1 sull'interfaccia del cavo della Pi. Sul banco il 2026-12-01 la Pi è su enp5s0 (il cavo
# di Thor, profilo thor-link): l'indirizzo si aggiunge solo a runtime, il profilo non cambia, e sparisce alla
# riconnessione o al riavvio. Con l'adattatore USB (enx00e04c360322) c'è già il profilo "bluerov"
nmcli device modify enp5s0 +ipv4.addresses 192.168.2.1/24

# linus: regola del firewall (ufw ha INPUT in DROP), la dai tu, sull'interfaccia del cavo. Serve solo al
# JSON che arriva dalla Pi: SSH e HTTP verso la Pi partono da linus e passano già
sudo ufw allow in on enp5s0 from 192.168.2.2 to any port 9002 proto udp

# SSH: la Pi del ROV e questa hanno lo stesso 192.168.2.2 ma chiavi diverse. La chiave di questa sta in
# known_hosts sotto il nome "hil-pi" (ssh_options del target), quella del ROV resta com'è. L'utente è andreas:
# sulla SD da banco "pi" non esiste, perché Raspberry Pi Imager ha riusato le impostazioni salvate (hostname
# "home", utente andreas, nel gruppo docker, sudo senza password)
cat >> ~/.ssh/config <<'EOF'

Host hil-pi
    HostName 192.168.2.2
    User andreas
    HostKeyAlias hil-pi
EOF
ssh-copy-id hil-pi

# backup prima di toccare la scheda (sulla Pi legge soltanto). MAVLINK esplicito: senza, lo script proverebbe
# anche udpin:0.0.0.0:14550 su linus, dove può arrivare l'heartbeat della piscina
ROV=hil-pi MAVLINK=udpout:192.168.2.2:14550 ~/Desktop/backup_bluos/backup_bluerov.sh /HDD2T/data/bluerov-backups/pi5-banco

# l'immagine dell'estensione per la Pi (arm64; su linus serve il binfmt di QEMU, vedi "Problemi")
python -m uw image rov
python -m uw deploy hil-pi --image --install-extension      # docker load sulla Pi + installazione manuale in kraken

# BlueOS: firmware SITL 4.7.2 (armhf, quello che BlueOS stesso usa su ARM), frame JSON, scheda SITL
python -m uw hil pi setup
python -m uw hil pi up                                     # fisica, relay, riavvio dell'autopilota
python -m uw hil pi params                                 # sitl.parm nell'eeprom.bin del SITL, poi riavvio
```

Ogni chiamata che modifica la Pi viene stampata (metodo, URL, corpo) e chiesta. Le chiamate sono: firmware, frame,
scheda, parametri, riavvio dell'autopilota, avvio del relay, `docker load`, installazione e riavvio
dell'estensione. `--dry-run` mostra tutto senza mandare niente, `--yes` risponde sì.

## Ogni volta

```bash
python -m uw hil pi up        # fisica qui (pid/log/statistiche in ~/.cache/uw/hil/hil-pi/), relay sulla Pi, riavvio autopilota
python -m uw hil pi status    # scheda, frame, firmware, heartbeat, relay (giro p50/p99), fisica (frequenza, RTF, step)
python -m uw smoke hil-pi     # heartbeat, disarmato, topic MAVROS, CPU, temperatura, get_throttled, foxglove, revisione
python -m uw hil pi fly       # pool_smoke via BlueOS (udpin 14660): arma, MANUAL, ALT_HOLD, stick. Solo con scheda SITL
python -m uw hil pi measure --minutes 15                   # output/hil_pi/<data>.csv e .json
python -m uw deploy hil-pi --image                         # nuova immagine: docker load, retag uw-rov:pi, riavvio con kraken
python -m uw hil pi down      # relay e fisica spenti. Il SITL resta fermo e stampa "resending servos" ogni secondo
```

Cockpit (app desktop) si collega a `http://192.168.2.2`, Foxglove a `ws://192.168.2.2:8765`. La registrazione si
attiva con `UW_RECORD=1` nei permessi dell'estensione, oppure a mano: `ros2 run rov_bringup record` dentro
l'estensione. I file vanno in `/usr/blueos/extensions/ros2/bags/`.

**Riavvii.** Fisica e SITL ripartono insieme: `up` riavvia l'autopilota quando avvia una fisica nuova. Riavviare uno
solo dei due teletrasporta il veicolo sotto un EKF già avviato (`docs/pool.md`).

Se è il SITL a riavviarsi da solo (per esempio dal pulsante in BlueOS), la fisica se ne accorge dal `frame_count` che
cala. Con `physics.on_sitl_restart: reset` riporta il veicolo alla posa di partenza, fermo, mentre il tempo continua:
un veicolo vero si accende in superficie, e un riavvio in profondità farebbe tarare la pressione di superficie lì.

## Tornare alla configurazione reale

- **Pi da banco senza Navigator:** `uw hil pi down`. La scheda resta SITL e non c'è altro da ripristinare.
- **Pi con Navigator:**
  1. `uw hil pi down`;
  2. in BlueOS, Autopilot Firmware: scheda **Navigator** (oppure `POST /ardupilot-manager/v1.0/board` con quella di
     `GET /available_boards`).

  I parametri della Navigator stanno in `firmware/storage/ArduSub.stg` e il SITL non li tocca, perché scrive in
  `firmware/eeprom.bin`. Il SITL lascia però i suoi `.BIN` in `firmware/logs/`, **insieme a quelli veri** (vedi
  "Problemi").
- **L'estensione `uw.rov`:** non fa niente al veicolo, perché il relay parte solo con `uw hil pi up`. Si toglie dalla
  pagina Extensions di BlueOS.

## Pi finta su linus

È la stessa procedura senza la Pi: un container docker-in-docker (`uw-hilpi-fakepi`, 172.31.251.2 sul bridge
`uw-hilpi0`) fa da Pi. Dentro gira `bluerobotics/blueos-core:1.4.7`, con i bind del bootstrap di BlueOS.

```bash
bash deploy/hil/pi/fakepi.sh up                  # la prima volta scarica blueos-core:1.4.7 dentro il dind
python -m uw image rov --platform linux/amd64    # uw-rov:<sha>-amd64
python -m uw deploy fakepi --image --install-extension --yes
python -m uw hil pi setup  --target fakepi --yes
python -m uw hil pi up     --target fakepi --yes
python -m uw hil pi params --target fakepi --yes
python -m uw hil pi fly    --target fakepi       # 13/13 il 2026-11-30
python -m uw smoke fakepi                        # 11/11 il 2026-11-30
bash deploy/hil/pi/fakepi.sh down                # i volumi tengono impostazioni e immagini
```

Serve un demone Docker separato perché kraken **rimuove ogni container `extension-*` che non conosce, e ne cancella
l'immagine**. Con il socket di linus ucciderebbe il rov-sim della piscina.

Senza la Pi, solo SITL e fisica su linus: `uw hil local up`, poi
`python3 sim/tools/pool_smoke.py --url udpin:0.0.0.0:14570 --simctl 127.0.0.1:9032`, poi `uw hil local down`.

## Misure

| | linus, SITL locale | Pi finta (linus) | Pi 5 (cavo) |
|---|---|---|---|
| frequenza / RTF | 400 Hz / 1,000 | 400 Hz / 1,00 | da misurare |
| giro per frame p50 / p99 / max (relay) | 0,59 / 0,80 / 1,34 ms | 0,62 / 0,89 / 1,46 ms | da misurare |
| step della fisica p50 | 0,46 ms | 0,49 ms | (linus) |
| reinvii (pacchetti persi) | 0 | 0 | da misurare |
| CPU di ArduPilot | 5 % di un core x86 | 4–5 % di un core x86 | da misurare (armhf su Cortex-A76) |
| CPU / memoria dell'estensione | – | 5 % / 148 MiB | da misurare |
| pool_smoke | 13/13 | 13/13 | da fare |

## Problemi noti

1. **Pacchetto perso = ArduSub fermo 1 s.** Vedi "Architettura". Va misurato sul cavo vero.
2. **SITL armhf sulla Pi 5 con pagine da 16K: funziona.** BlueOS 1.4.7 usa `SITL_arm_linux_gnueabihf` (32 bit)
   su qualsiasi ARM, e la Pi da banco ha il kernel `6.6.31+rpt-rpi-2712` con `getconf PAGESIZE` = 16384. Il
   binario però parte (provato il 2026-12-01 in `/tmp` sulla Pi: `--help`, poi `--model JSON` fino a "No JSON sensor
   message received"), per due motivi:
   - il kernel ha `CONFIG_COMPAT=y`;
   - il binario è statico e i suoi segmenti `LOAD` sono allineati a 64K (`readelf -lW`), quindi si caricano anche
     con pagine da 16K.

   Ripieghi, se una versione futura non partisse:
   - un SITL aarch64 compilato su linus. L'"Upload firmware file" di BlueOS lo accetta: `_validate_elf` in
     `firmware/FirmwareInstall.py` vuole un ELF della stessa architettura del sistema (o ARM su AArch64) con board
     type SITL;
   - `kernel=kernel8.img` (pagine da 4K) in `config.txt`, solo dopo averlo chiesto.
3. **`.BIN` del SITL nella cartella dei log veri.** Su una Pi con Navigator, `uw logs pull` li scaricherebbe come
   log del veicolo. Si distinguono dal board type SITL dentro il log: **ancora da etichettare**.
4. **All'avvio il SITL manda PWM 0 per circa 1 s.** Prima di `1f4ba01` il nostro modello T200 lo leggeva come
   retromarcia piena su tutti e otto i motori, e il Heavy saltava fuori dall'acqua di 0,7 m a ogni avvio del SITL,
   anche nella piscina. Ora sotto i 500 µs vuol dire nessun impulso, quindi spinta zero.
5. **ArduSub 4.7.** `SYSID_THISMAV` non esiste più (si chiama `MAV_SYSID`). I default di SERVO9 e SERVO10 sono
   scambiati rispetto a `pool.parm` (9 = luci, 10 = tilt): `sitl.parm` li rimette come li legge la scena della
   piscina.
6. **Immagine arm64 su linus.** Serve il binfmt di QEMU (`docker run --privileged --rm tonistiigi/binfmt --install
   arm64`), oppure si builda sulla Pi stessa: l'immagine base è già lì e `Dockerfile.rov` non scarica niente.
7. **La Pi del ROV vera è a 32 bit** (Pi 4, Raspbian 11 armv7l, dal backup del 2026-11-27), e
   `itskalvik/blueos-ros2` esiste solo amd64/arm64. Quindi `uw deploy rov` non può girare sul ROV così com'è: è fuori
   da questo lavoro.
8. **Endpoint per i test.** `uw hil pi fly` usa l'endpoint udpin 0.0.0.0:14660 di BlueOS ("Ping360 Heading", sempre
   presente). Il "GCS Client Link" manda a `192.168.2.1:14550`, che su linus ufw blocca: Cockpit non ne ha bisogno,
   perché passa da BlueOS via websocket.
