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
python -m uw hil pi bench --minutes 15 --yes            # mentre si vola: bag light + ping ogni 0,2 s + measure ogni
                                                         # 5 s; poi la bag in /HDD2T/data/hil_pi/bags (<data>_bench.*)
python -m uw deploy hil-pi --image                         # nuova immagine: docker load, retag uw-rov:pi, riavvio con kraken
python -m uw hil pi down      # relay e fisica spenti. Il SITL resta fermo e stampa "resending servos" ogni secondo
```

**Mondi.** `up` fa girare la fisica nella vasca prove (`pool.yaml`). Con `--preset` gira in un altro mondo:

```bash
python -m uw hil pi down                      # il mondo si cambia solo da spento: SITL e fisica ripartono insieme
python -m uw hil pi up --preset gate30        # il sito in mare aperto con il portone, corrente del portone compresa
python3 sim/tools/simctl.py --addr 127.0.0.1:9031 gate --speed -0.6 --ramp 10   # la corrente dal vivo (9031 = HIL)
```

`hil_pi` resta sempre l'ultimo preset, quindi le impostazioni del collegamento vincono su quelle del mondo.
`status` riporta il mondo in uso. Se la fisica gira già in un altro mondo, `up` si rifiuta di partire.

**Con Isaac (scena e camera).** In questo modo la fisica è quella dell'app della piscina, non quella di `uw hil`:

```bash
python -m uw hil pi down                    # (oppure solo la fisica di uw hil: il relay può restare acceso)
python -m uw pool --preset gate30 --preset hil_pi --set stream.url=rtsp://127.0.0.1:8654/hil
python -m uw hil pi up --isaac              # relay, poi riavvio dell'autopilota con la fisica di Isaac
# una volta per Pi: la camera in BlueOS come sorgente "Redirect" (sim/tools/pool_blueos_setup.py, set_stream)
#   rtsp://192.168.2.1:8654/hil  ->  Cockpit. Su linus si vede anche in http://localhost:8889/hil
```

Lo stream va sul mediamtx della piscina, con un percorso suo (`/hil`). `status`, `measure` e `bench` con `--isaac`
leggono la fisica dal suo canale di controllo (127.0.0.1:9031): lo step viene dato come p95.

Il 2026-12-01 con gate30 il collegamento ha tenuto 400 Hz, con giro p50 1,5 / p99 3,5–4,3 ms, step p50 1,2–1,3 ms e
nessun reinvio dopo l'avvio; `fly` ha passato 13/13. C'era anche l'Isaac della piscina M12 sulla stessa RTX 3080:
7,8 GB di VRAM su 10, GPU al 100 %.

Con `gate30` la corrente del portone raddoppia il costo di un passo: 578 µs contro 292, misurati su linus il
2026-12-01. Sta ancora nei 2,5 ms per frame a 400 Hz. Isaac (camera, grafica) e la piscinona non sono ancora
collegati all'HIL.

Cockpit (app desktop) si collega a `http://192.168.2.2`, Foxglove a `ws://192.168.2.2:8765`. La registrazione si
attiva con `UW_RECORD=1` nei permessi dell'estensione, oppure a mano: `ros2 run rov_bringup record` dentro
l'estensione. I file vanno in `/usr/blueos/extensions/ros2/bags/`.

**Layout di Foxglove:** `ros/src/rov_bringup/foxglove/rov1_telemetry.json`. Si apre la connessione "Foxglove
WebSocket" su `ws://192.168.2.2:8765`, poi dal menu dei layout si sceglie "Import from file…". Contiene:

- **Assetto:** rollio, beccheggio, rotta e velocità angolari in gradi, nella convenzione di Cockpit (FRD/NED). Li
  calcola uno script utente dal quaternione ENU di MAVROS.
- **Profondità e pressione:** profondità positiva verso il basso, da `rel_alt`, e pressione statica.
- **Motori:** PWM agli otto motori (`rc/out`).
- **Pilota:** comandi del pilota (`rc/in`).
- **Stato:** armato e modo, anche nel tempo.
- **Messaggi:** i messaggi di ArduSub.
- **Posa:** la posa dell'EKF in 3D.

Gli stessi topic sono nel profilo `light`, quindi il layout apre anche le bag. Le frequenze sono quelle che ArduSub
manda sul suo link verso il router (SR0_*): IMU 10 Hz, profondità 3 Hz, posa e `rc/out` 2 Hz.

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

## Da Windows

Da un PC Windows con `install.bat` già fatto ([deploy/hil/windows/pool/README.md](../deploy/hil/windows/pool/README.md), §0) e la Pi sul cavo:

```bat
hil.bat setup      :: una volta: indirizzo 192.168.2.1 sulla scheda che scegli, firewall, chiave SSH (password della Pi)
hil.bat check      :: cosa manca
hil.bat            :: fisica qui, relay sulla Pi, riavvio dell'autopilota. Ctrl+C ferma tutto. Con --preset gate30: un altro mondo
hil.bat fly        :: da una seconda finestra: il volo automatico. ARMA il veicolo simulato
hil.bat status     :: e smoke, measure, params, ... come `uw hil pi`
```

- **La fisica è un processo di Windows**, quindi i pacchetti della Pi arrivano al suo indirizzo e passano dal suo firewall: la regola `uw-hil-json` apre UDP 9002 solo a 192.168.2.2.
- **Il resto è `uw hil pi ... --external-physics` dentro WSL**, con la sua chiave SSH. Legge la fisica dal canale di controllo (porta 9031), come con Isaac: su 127.0.0.1 con Windows 11, sull'indirizzo di Windows nella rete di WSL con Windows 10.
- **Una Pi nuova** si prepara con `hil.bat pi-setup` e `hil.bat params`, oppure da linus. L'immagine dell'estensione si costruisce e si installa solo da linus (`uw deploy hil-pi --image`).
- **Un solo PC alla volta:** linus e Windows usano entrambi 192.168.2.1.

Provato il 2026-12-07 sulla Pi finta, con la fisica nel Python di Windows sotto Wine: 400 Hz, 0 reinvii, `fly` 13/13, anche con il canale di controllo fuori dal loopback come su Windows 10. Poi nelle VM di prova su linus, sempre con la Pi finta: Windows 11 il 2026-12-07 e Windows 10 22H2 il 2026-12-10, `fly` 13/13 e `smoke` 11/11 su entrambi. Con la Pi vera da un Windows vero non ancora.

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

Pi 5: `uw hil pi bench` del 2026-12-01, 15 minuti, 180 campioni ogni 5 s. Il veicolo era **a riposo**: disarmato, in
MANUAL, con i motori a 1500 µs per tutta la bag. Quindi è la misura di base, non quella in volo. I file sono:

- `output/hil_pi/2026-12-01_164928_bench.*`;
- la bag in `/HDD2T/data/hil_pi/bags/2026-12-01_15-49-28_light`.

Dove ci sono intervalli, sono il minimo e il massimo tra i campioni.

| | linus, SITL locale | Pi finta (linus) | Pi 5 (cavo), a riposo |
|---|---|---|---|
| frequenza / RTF | 400 Hz / 1,000 | 400 Hz / 1,00 | 400 Hz / 1,000 (0,995–1,006) |
| giro per frame p50 / p99 / max (relay) | 0,59 / 0,80 / 1,34 ms | 0,62 / 0,89 / 1,46 ms | 0,74 / 1,5 (0,98–5,9) / 94 ms (problema 11) |
| ping sul cavo p50 / p99 / max | – | – | 0,117 / 0,182 / 0,296 ms (1072/1072) |
| step della fisica p50 / p99 (linus) | 0,46 ms / – | 0,49 ms / – | 0,51 / 0,85 ms |
| reinvii, frame persi, stall | 0 | 0 | 0 su circa 360 000 frame |
| CPU di ArduPilot | 5 % di un core x86 | 4–5 % di un core x86 | 4,4 % di un Cortex-A76 (max 6,2) |
| CPU della Pi (4 core) | – | – | 8,6 % (max 33) |
| CPU / memoria dell'estensione | – | 5 % / 148 MiB | 8,9 % (max 17) / 332 MiB |
| temperatura, throttling | – | – | 50–53 °C, mai |
| load di linus / CPU della fisica | – | – | 4,6 (2–19,6) / 24 % di un core |
| pool_smoke (`uw hil pi fly`) | 13/13 | 13/13 | 13/13 (2026-12-01; ALT_HOLD 2,0 cm picco-picco in 8 s) |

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
9. **MAVROS dopo un riavvio dell'autopilota.** `/restart` di BlueOS riavvia anche il router, e MAVROS perde la
   connessione TCP sulla 5777. Si ricollega da solo ogni 30 s, e intanto scrive "channel closed" nel log. Quindi
   `uw smoke` lanciato subito dopo `up` o `params` può trovare i topic fermi: basta aspettare 30 s.
10. **Il carico di linus si vede nel giro per frame.** La fisica è un processo normale di linus (nice 0). Il
    2026-12-01 c'erano Foxglove (circa 2,8 core, quasi tutti nel processo renderer) e la piscina Isaac dell'altra
    sessione, con load 17 su 8 core. Il ping sul cavo restava 0,12 ms, ma:
    - lo step della fisica era p99 4 ms (max 10), contro 0,77 ms a linus scarico;
    - il giro del relay era p99 7 ms (max 17), contro 1,2 ms.

    RTF e reinvii restavano 1,00 e 0: il SITL recupera da solo i frame lenti. `bench` registra `linus_load1` e la
    CPU della fisica, così si sa in che condizioni è stata fatta la misura. Per dare la precedenza alla fisica:
    `sudo renice -n -10 -p $(cat ~/.cache/uw/hil/hil-pi/physics.pid)`.
11. **Picchi di giro sulla Pi: probabilmente la quota di CPU dell'estensione.** Nel bench i due giri peggiori, 94 e
    51 ms, sono capitati con linus scarico (load 2–6) e con uno step della fisica breve (2,4 e 1,3 ms). Quindi il
    ritardo non era né sul cavo né nella fisica. Il cgroup dell'estensione (`CpuQuota` 200000, cioè 2 core su
    periodi da 100 ms) riporta `nr_throttled 4, throttled_usec 105039` dall'avvio del container: un throttling da
    circa 94 ms tiene fermo il relay per un periodo intero, e con il lockstep ferma ArduSub.

    Va tenuto presente che anche i `docker exec` entrano in quel cgroup: quelli di `measure` e `smoke`, e i comandi
    `ros2` lanciati a mano. Ripieghi possibili, da decidere:
    - una quota più alta per la Pi da banco;
    - il relay in un container suo, senza quota.
