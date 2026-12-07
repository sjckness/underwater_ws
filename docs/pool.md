# M11 — La vasca prove: BlueROV2 Heavy pilotato con BlueOS, Cockpit e gamepad

Una vasca 50 × 25 m con 5 m d'acqua (dal 2026-11-27; la 10 × 10 × 5 m di M11 con `--preset pool10`) in Isaac Sim, con un BlueROV2 Heavy che si pilota **come quello vero**:
- gamepad Bluetooth sul PC;
- Cockpit e BlueOS aperti nel browser;
- ArduSub che comanda gli otto motori.

Isaac fa solo la fisica del veicolo e la camera di bordo, più un DVL Water Linked A50 emulato che alimenta ArduSub attraverso la vera estensione DVL di BlueOS (POSHOLD come sul ROV vero). Niente bolle, niente sonar.

In acqua ci sono otto oggetti che un YOLO COCO riconosce (un sub, una canoa, una bici, una sedia, una bottiglia, una valigia, uno zaino, un pallone) e si può accendere una corrente, anche dal vivo.

Questo file è la guida operativa. Il resto è nel codice:
- l'app: `sim/pool.py`, `sim/pool_scene.py`, `sim/camera_uw.py`, `sim/video.py`;
- la fisica: `vehicles/common/physics_proc.py`;
- il DVL: `vehicles/common/a50.py` (il dispositivo in rete), `vehicles/common/dvl.py` (fasci, rumore, aggancio al fondo), `physics/pool_geometry.py` (cosa colpiscono i fasci);
- lo stack: `deploy/docker/pool/compose.yaml`;
- la configurazione: `sim/config/pool/` (gli oggetti in `sim/config/pool/objects.yaml`);
- la corrente e il canale di controllo: `vehicles/common/current.py`, `vehicles/common/simctl.py`, `sim/tools/simctl.py`.

## Come è fatto

```
 PC operatore ─ browser: BlueOS + Cockpit  ◄── gamepad Bluetooth (sulla Work: http://localhost)
        ▲ video WebRTC            │ MAVLink via mavlink2rest (MANUAL_CONTROL a 25 Hz)
 BlueOS 1.5 beta, board "Manual" ── in WSL2 sulla Work (rete mirrored)
        │ pull RTSP (sorgente "Redirect")   ▲ MAVLink UDP 14551
 ── macchina della simulazione (linus in docker, oppure la Work nativa) ─────────────────────────────
  mediamtx :8654 ◄── H.264 ── python -m uw pool (Isaac headless: vasca, ROV, camera, acqua, encoder)
                                     ▲ shared memory: posa, tilt camera, luci
                  vehicles.common.physics_proc (Fossen, 400 Hz) ◄── UDP 9002 lockstep ──► ArduSub SITL 4.5.7 (Heavy)
                    └─ DVL A50 emulato: TCP 16171 (JSON), HTTP 8061 ──► estensione Water Linked DVL di BlueOS
                                                                          └─► VISION_POSITION_DELTA ad ArduSub
```

- **La fisica gira in un processo separato** e segue l'orologio di parete. SITL, BlueOS e il pilota vedono sempre il tempo reale: se il render rallenta perde fotogrammi, non tempo di simulazione.
- **SITL resta accanto alla fisica**: il link JSON è un andata-e-ritorno lockstep a 400 Hz, quindi su loopback. Tra le macchine passano solo MAVLink (UDP, leggero) e il video (RTSP su TCP). Vanno bene LAN o Tailscale.
- **BlueOS su linus.** In rete host BlueOS vuole le porte 80 (UI) e 8000 (ardupilot-manager), entrambe occupate su linus (80 da OnlyOffice).
  - Sulla Work va in WSL2 con la rete host: profilo `work` (tutto sulla Work, con l'estensione DVL) o `blueos` (solo BlueOS, per lo scenario A).
  - Su linus gira in un container non privilegiato su una sua rete bridge, all'indirizzo fisso 172.31.250.2 (profilo `blueos-local`, scenario C).
- **Perché la board "Manual".** Esiste da BlueOS 1.5.0-beta.3: BlueOS non lancia un autopilota suo e prende il MAVLink da SITL. La board "SITL" delle 1.4 stabili lancerebbe ArduSub dentro BlueOS, lontano dalla fisica.

## Preparazione (una volta)

**Sulla macchina della simulazione:**
1. **Modello 3D del ROV.** Lancia `python -m uw py vehicles/bluerov2_heavy/fetch_bluerov2.py`.
   - Scarica la Heavy di Blue Robotics da BlueSim (ricavata dal loro CAD, già decimata, 126 k triangoli) e la converte in `vehicles/bluerov2_heavy/assets/bluerov2_heavy.usd`.
   - Il file non va in git, per licenza (GPL-2.0) e dimensione.
   - Senza questo file la vasca mostra un parallelepipedo delle stesse misure.
2. **Immagine di ArduSub SITL.** Lancia `docker compose -f deploy/docker/pool/compose.yaml build sitl` (circa 3 minuti).

**Sulla Work:** la guida passo per passo è [deploy/hil/windows/pool/README.md](../deploy/hil/windows/pool/README.md) (installazione, avvio, verifica, problemi noti). In breve:
1. Copia `deploy/hil/windows/pool/wslconfig.example` in `%UserProfile%\.wslconfig`, poi esegui `wsl --shutdown`.
2. In una distro Ubuntu WSL dedicata, dal repo: `bash deploy/hil/windows/pool/setup_blueos_wsl.sh`.
   - Abilita systemd e installa Docker Engine, non Docker Desktop: BlueOS vuole la vera rete host.
   - La prima volta chiede di riavviare la distro: rilancialo dopo.
3. Solo se SITL o il browser stanno su un'altra macchina: `deploy\hil\windows\pool\firewall_pool.bat`, da amministratore.

## Avvio

### Scenario A: simulazione su linus, BlueOS sulla Work

**Su linus:**
```bash
BLUEOS_HOST=<IPv4 della Work, LAN o Tailscale> docker compose -f deploy/docker/pool/compose.yaml up -d sitl mediamtx
python -m uw pool                 # headless; --gui per vedere il viewport, --view chase per la vista da dietro
sudo ufw allow in on tailscale0 to any port 8654 proto tcp    # una volta: la Work deve leggere lo stream
```

**Sulla Work, in WSL:**
```bash
docker compose -f deploy/docker/pool/compose.yaml --profile blueos up -d blueos
python3 sim/tools/pool_blueos_setup.py --blueos http://localhost --rtsp rtsp://<IP di linus>:8654/rov
```

### Scenario B: tutto sulla Work

Isaac e la fisica nativi su Windows; SITL, mediamtx, BlueOS e l'estensione DVL in WSL2 (profilo `work`). Guida completa: [deploy/hil/windows/pool/README.md](../deploy/hil/windows/pool/README.md).

```bat
pool.bat                  :: dalla radice del repo: controlli, installazione la prima volta, modelli, Cockpit, poi la vasca
pool.bat --gui            :: con la finestra di Isaac;  pool.bat --check dice solo cosa manca
pool.bat --test           :: senza Isaac ne' GPU: tutto su e volo automatico;  install.bat prepara un PC nuovo
```

`pool.bat` (M12) fa da solo l'installazione della guida (WSL, Docker, modelli 3-D, Cockpit) e poi chiama `deploy\hil\windows\pool\run_pool.bat`. Quello si può usare anche da solo e fa tutto lui:
- porta su lo stack in WSL (`deploy/hil/windows/pool/stack.sh up`);
- riavvia SITL;
- configura BlueOS e il DVL in background, appena il veicolo c'è;
- lancia Isaac con il profilo `workstation` (30 fps, riflessi accesi).

Con la rete mirrored di WSL (Windows 11), il `127.0.0.1` di WSL è quello di Windows. Su Windows 10 non c'è, e `pool.bat` usa gli indirizzi della rete NAT (guida, "Windows 10 e 11"):
- SITL raggiunge la fisica su 9002;
- l'estensione DVL raggiunge l'A50 emulato su 16171 e 8061, che sulla Work ascolta solo su loopback;
- Isaac pubblica su mediamtx su 8654.

**Da verificare** al primo avvio (non provato). Le alternative, senza toccare file in git, sono nella guida, §5:
- `deploy/docker/pool/.env` con `PHYSICS_HOST` e `DVL_HOST`;
- `--set physics.bind=0.0.0.0` e `--set dvl.device.bind=0.0.0.0`.

### Scenario C: tutto su linus (Isaac con la GUI, BlueOS locale, Cockpit desktop)

```bash
BLUEOS_HOST=172.31.250.2 docker compose -f deploy/docker/pool/compose.yaml --profile blueos-local up -d
python3 -m uw pool --gui          # viewport alle spalle del ROV; --gui-view onboard|free per cambiarlo
python3 sim/tools/pool_blueos_setup.py --blueos http://127.0.0.1:28080 --rtsp rtsp://172.31.250.1:8654/rov \
    --dvl http://172.31.250.3     # in un altro terminale, con uw pool già partito (serve il DVL)
~/.local/opt/cockpit-1.19.0/Cockpit-linux-x86_64-1.19.0.AppImage --no-sandbox
```

- **BlueOS** è su `http://localhost:28080` (oppure `http://172.31.250.2`).
- **La pagina dell'estensione DVL** è su `http://172.31.250.3`: stato, assetto, traccia sulla mappa. Il profilo avvia anche l'estensione (`dvl`) e il suo gateway (`dvl-gateway`): vedi "Il DVL" sotto.
- **Cockpit desktop** (v1.19.0, AppImage da github.com/bluerobotics/cockpit/releases) si collega con *Settings → General → Global vehicle address* = `172.31.250.2`.
  - `--no-sandbox` serve su Ubuntu 24.04, che vieta i namespace utente senza privilegi (`kernel.apparmor_restrict_unprivileged_userns = 1`): senza, Electron non parte.
- **La camera di bordo con l'acqua** è in Cockpit, oppure nel browser su `http://localhost:8889/rov` (il viewer WebRTC di mediamtx). Il viewport di Isaac mostra il render grezzo, senza il post-processing dell'acqua.
- **Gamepad:** un controller USB o Bluetooth collegato a linus, letto da Cockpit.
- **Stop:** `Ctrl-C` su `uw pool`, poi `docker compose -f deploy/docker/pool/compose.yaml --profile blueos-local down`. BlueOS tiene la configurazione nel volume `uw-pool_blueos_local_config`, l'estensione DVL in `uw-pool_dvl_settings`.
- **Riavvia SITL insieme alla fisica.** Un nuovo `uw pool` rimette il ROV al punto di partenza, ma l'EKF di ArduSub resta dov'era. La prua stimata ci mette decine di secondi a raggiungere quella vera, e intanto POSHOLD e la navigazione stimata lavorano su una prua sbagliata (misurato: 20–25° di errore, 45 cm su 1 m di traccia). Quindi, prima di ogni `uw pool`: `docker compose -f deploy/docker/pool/compose.yaml restart sitl`. `pool_smoke.py` lo controlla.

### Pilotare

- **Browser.** Apri `http://localhost` sulla Work (o `http://<IP della Work>` da un altro PC) e poi Cockpit.
  - Cockpit si installa da BlueOS: *Extensions → Cockpit → Install*.
  - In alternativa c'è l'app desktop di Cockpit, che legge il joystick con SDL.
- **Gamepad.** Va accoppiato in Bluetooth al PC dove gira il browser.
  - Su `http://localhost` la Gamepad API funziona senza https.
- **Focus.** In Cockpit attiva l'opzione che continua a mandare l'input quando la finestra perde il focus. Altrimenti dopo 3 s scatta `FS_PILOT_INPUT` e il ROV si disarma.
- **Mappa di partenza** (quella di `sub.parm`, che Cockpit riprende):
  - stick per avanti, laterale, yaw e salita/discesa;
  - tasti per arm/disarm, MANUAL / STABILIZE / DEPTH HOLD;
  - tilt della camera (SERVO9) e luci Lumen (SERVO10).

  La simulazione legge tilt e luci dal PWM, come sul ROV vero.
- **Modi.** MANUAL, STABILIZE e ALT_HOLD (depth hold) funzionano sempre. POSHOLD funziona con il DVL, come sul ROV vero: nello scenario C (provato) e nel B (profilo `work`, non ancora provato sulla Work). Senza DVL l'EKF non ha posizione orizzontale e POSHOLD non si attiva.
- **Acqua torbida.** `python -m uw pool --preset turbid` (visibilità circa 5,8 m) oppure `--preset murky` (circa 2,5 m); per un valore qualsiasi `--set water.turbidity_per_m=X`. Vedi "Torbidità" sotto.
- **Vista da fuori.** `python -m uw pool --view chase` manda nello stream una camera alle spalle del ROV invece di quella di bordo.
  - Con `--gui` il viewport di Isaac è alle spalle del ROV per default (`--gui-view chase`); lo stream resta quello di bordo.

### Controllo senza BlueOS

`python -m uw py sim/tools/pool_smoke.py` pilota il veicolo via MAVLink sulla seconda uscita di SITL (UDP 14560), come farebbe Cockpit, e verifica:
- i parametri;
- l'armamento;
- la discesa;
- ALT_HOLD;
- avanti, laterale e yaw;
- la profondità del baro rispetto a quella simulata;
- la risalita;
- luci e tilt;
- il disarmo.

Con `--dvl` (estensione DVL attiva e configurata) verifica anche: l'EKF ha la velocità orizzontale, POSHOLD si attiva e tiene il posto, si sposta con lo stick e tiene il nuovo posto, e la posizione stimata da ArduSub segue quella vera. Prima di tutto controlla che la prua stimata da ArduSub coincida con quella vera (entro 3° per 5 s).

Per provare SITL senza GPU c'è la fisica da sola: `python -m uw py -m vehicles.common.physics_proc` (il ROV è invisibile ma vola, e il DVL emulato c'è anche qui).

## Dimensioni della vasca

`pool.size` in `sim/config/pool/pool.yaml`: **50 × 25 m** con 5 m d'acqua, la pianta di una vasca olimpica con la profondità di una vasca da tuffi.
- `--preset pool10` riporta la 10 × 10 m di M11, con i suoi oggetti dove erano.
- Seguono la dimensione da soli: pareti, fondo, griglia, superficie, scaletta (2 m dalla parete x = L), DVL e limite morbido della fisica. Le luci del soffitto sono una ogni `lights.ceiling.spacing_m` (5 m: 2 × 2 nella piccola, 10 × 5 nella grande). Gli oggetti sono messi in frazioni di L e W.
- Non seguono la dimensione, quindi stanno nel preset: partenza del ROV, piano lontano della camera, disposizione degli oggetti COCO.
- In entrambe il ROV parte a galla vicino alla parete y = 0, a metà lunghezza, rivolto verso la parete opposta. Gli oggetti sono davanti, tra 3 e 15 m.

**Costo misurato** (2026-11-27, linus, RTX 3080, 150 s di `uw pool` dalla partenza, profilo `linus`):

| | 10 × 10 | 50 × 25 |
|---|---|---|
| Stream | 29,92 fps | 29,92 fps |
| Render, media / p95 | 7,27 / 8,16 ms | 7,39 / 8,30 ms |
| Post-processing dell'acqua | 1,55 ms | 1,56 ms |
| VRAM del processo, picco | 3,02 GB | 3,12 GB |
| Stalli della fisica | 0 | 0 |

Il render costa per pixel, non per metro quadro. La vasca grande aggiunge solo 46 luci rettangolari e qualche quad, quindi è diventata la default.

## Il sito con il portone (`--preset gate30`)

Mare aperto invece della vasca piastrellata: `python -m uw pool --preset gate30` (con `--preset murky` o `turbid` per cambiare l'acqua). Il preset è `sim/config/pool/presets/size/gate30.yaml`; la geometria sta in `physics/site_geometry.py`, l'aspetto in `sim/site_scene.py`, la corrente del portone in `vehicles/common/gate_flow.py`.

**Cosa c'è.**
- Un'area 30 × 30 m con 30 m d'acqua. Fondale sconnesso: ondulazioni, grumi e buche, solchi di ancore, la buca di erosione davanti e dietro l'apertura, limo accumulato contro il muro. Texture sporca: fango, sabbia increspata, ghiaia, conchiglie, una pellicola d'alghe.
- Un muro di cemento lungo x a y = 18 m, spesso 1,5 m, alto 11 m sulla soglia, con un'apertura di **8 m netti** (`site.gate.opening_m`) alta 7 m.
- Due guide a U in acciaio da **20 cm** (`guide_thickness_m`) davanti al muro, ai lati dell'apertura; dentro scorre un cancello a sbarre (passo 40 cm, traversi ogni 1,6 m). `site.gate.open` lo alza: 0 = chiuso sulla soglia, 1 = tutto su. Sopra, il portale con l'argano e le due funi.
- Rocce, cemento rotto ai piedi del muro, gomme, tubi, assi, lattine, ferri. Gli oggetti COCO del catalogo poggiano sul fondale (`z` è sopra il fondale locale) e il sub è davanti al cancello.
- Incrostazioni sulle strutture (`site.fouling`): cirripedi, ciuffi di cozze, spugne, alghe filamentose che pendono e ondeggiano, limo depositato su ogni sporgenza rivolta in alto. Di più in basso (`low_bias_m`) e sull'acciaio. Solo visive: il DVL non le vede (pochi centimetri).
- Kelp a ciuffi sul fondale; neve marina attorno al ROV; foglie, plastica, rametti, schiuma, fango che vagano per tutta l'area; un flusso di detriti vicino all'apertura.
- Acqua verde costiera torbida: `turbidity_per_m` 0,70, una sagoma scura sparisce a circa 5 m. La luce è quella che resta a 25–30 m (un sole debole e largo, una dome verde): contano le Lumen del ROV.

Il DVL vede il fondale vero (un heightfield, `site_geometry.Seabed.ray`) e tutti i solidi: muro, guide, sbarre, rocce, detriti. Fra due sbarre il fascio passa.

**Non è fisica di contatto**, come nella vasca: niente collisioni, il ROV attraversa muro, cancello e rocce. Il solo limite è la scatola morbida di `pool.size`.

**Partenza.** Il ROV parte a galla, 12 m prima del muro, rivolto verso di esso: ~28 m di discesa. Partire già sul fondo si può (`--set vehicle.start=[15,12,2.5,90]`), ma ArduSub azzera la profondità all'avvio e la segnerebbe 0 m lì sotto.

### La corrente del portone

`site.flow`: l'acqua passa dall'apertura sotto il cancello con velocità media `U(t)`; **`U > 0` esce dal portone verso −y** (il lato della partenza), `U < 0` entra. È un campo nello spazio, non uniforme: spinge il ROV nella dinamica (si somma a `current:`) e trasporta le particelle nella scena.

**Il modello** (cinematico, non CFD):
1. *In pianta, mediato sulla profondità.* Su ciascun lato del muro la velocità media della colonna è il gradiente di un flusso potenziale nel rettangolo fra il muro e i tre lati aperti: niente flusso attraverso il muro tranne nell'apertura, dove la velocità normale è `U h / D` (`h` l'altezza sotto il cancello, `D` la profondità), e `phi = 0` sui lati aperti. La soluzione è una serie di seni chiusa. È a divergenza nulla: **quello che passa dall'apertura esce (o entra) dai tre lati aperti**, di più dalle parti vicine. Un lato è sorgente, l'altro pozzo; il segno di `U` li scambia.
2. *In verticale, uno strato di getto che si allarga.* Il trasporto di ogni colonna sta in uno strato sul fondo spesso `h + spread · r` (`r` la distanza dall'apertura), al massimo la profondità: nell'apertura l'acqua va a `U` per l'altezza del varco, lontano il profilo è uniforme. Colonna per colonna il trasporto è quello del punto 1, quindi il bilancio di massa resta.

Nel varco (dentro lo spessore del muro) l'acqua va a `U` fra la soglia e il cancello; nel cemento è ferma. Limiti: niente velocità verticale, niente ricircolo o vortici; il getto si apre di lato come il flusso potenziale, più largo e morbido di un getto turbolento vero.

**I parametri** (`site.flow`):

| Chiave | Cosa |
|---|---|
| `speed_mps` | velocità media nell'apertura [m/s], + = esce verso −y |
| `amplitude_mps`, `period_s` | un'oscillazione lenta in più (tipo marea); con `amplitude_mps` > `speed_mps` il verso si inverte per una parte del periodo |
| `gust` | fluttuazioni turbolente (`sigma_mps`, `time_s`), lo spettro di `current.gust` |
| `table` | `[[t_s, speed_mps], ...]` al posto di velocità e oscillazione, si ripete |
| `ramp_s` | rampa da acqua ferma all'avvio |
| `spread` | quanto si ispessisce lo strato del getto per metro dall'apertura |

Dal vivo, col canale di controllo: `python3 sim/tools/simctl.py gate --speed -0.6 --ramp 10` (0,6 m/s **dentro** il portone, in 10 s simulati), oppure `{"op": "set_gate", ...}`. La velocità corrente nell'apertura arriva alla scena dalla memoria condivisa della fisica (`GATE_U`), così le particelle girano quando gira l'acqua. `hello` riporta lo stato del portone in `gate`.

## Oggetti COCO

Otto oggetti che hanno senso sott'acqua e che un YOLO addestrato su COCO conosce. Il catalogo è `sim/config/pool/objects.yaml`: per ogni oggetto la classe COCO, le dimensioni reali, il materiale acustico e la sorgente del modello 3-D. La disposizione è `pool.objects`.

| id | classe COCO | modello | licenza |
|---|---|---|---|
| `diver` | person | "Deep Diver", sub con muta, bombola e pinne, in posa di nuoto, a 0,5 m dal fondo | CC-BY-4.0, Miguelangelo Rosario |
| `canoe` | boat | "Canoe", canoa in legno, 3,65 m | CC-BY-4.0, BoatUS Foundation |
| `bicycle` | bicycle | "Bike", bici da città con cestino | CC-BY-4.0, krichwow |
| `chair` | chair | "Plastic Monobloc Chair 01", la sedia bianca da bordo piscina | CC0, Kuutti Siitonen (Poly Haven) |
| `bottle` | bottle | "Water Bottle", bottiglia d'acqua da 1,5 l | CC-BY-4.0, Microsoft |
| `suitcase` | suitcase | "Luggage", trolley nero con la maniglia alzata | CC-BY-4.0, KoteTheCat |
| `daypack` | backpack | "Backpack", zainetto grigio | CC-BY-4.0, typhomnt |
| `ball` | sports ball | "Soccer Ball", pallone bianco e nero | CC-BY-4.0, typhomnt |

Nel catalogo ci sono anche `rowboat` (una barca a remi) e `backpack` (uno zaino tattico, da fotogrammetria): provati, YOLO li riconosce peggio.

**Preparazione (una volta):**

```bash
python -m uw py sim/tools/fetch_props.py          # scarica, controlla lo sha256, converte in USD (Kit), scala e centra
python3 sim/tools/fetch_props.py --list           # cosa c'è, con le licenze
```

- I file vanno in `assets/props/<id>/<id>.usd`, fuori da git per licenza e dimensione. `assets/props/ATTRIBUTION.md` ha i crediti chiesti da CC-BY.
- Le sorgenti sono fissate: Objaverse a una revisione di Hugging Face, Poly Haven con lo sha256 di ogni file.
- Il modello è scalato in modo uniforme sulla dimensione più grande del catalogo e messo con l'origine al centro della base.
- I materiali glTF trasparenti ("BLEND") diventano opachi: la bici altrimenti spariva.
- **Senza i modelli** la vasca mostra al loro posto un parallelepipedo (o una sfera) delle stesse misure.

**Il DVL li vede**: il catalogo dà a ogni oggetto un solido (box ruotato o sfera) delle sue misure, nella stessa lista di scaletta e props (`physics/pool_geometry.py`). I materiali acustici sono `plastic`, `steel`, `neoprene`, `fabric`.

**Ogni oggetto ha la sua etichetta semantica** (la classe COCO), quindi Replicator ne dà i box 2-D: la base per misurare un detector, o per addestrarne uno.

### Quanto li vede YOLO

`uw pool --views NOME` non fa partire né la fisica né lo stream. Mette la camera davanti a ogni oggetto, a 2, 3, 4, 6 e 8 m da quattro direzioni, e scrive i fotogrammi con l'acqua applicata, più i box veri di Replicator. Poi `sim/tools/eval_views.py` fa girare il modello e conta i colpi: classe giusta, IoU ≥ 0,5 con il box vero.

```bash
python -m uw pool --views lit --view-height -0.2 --view-lights 1.0 [--preset turbid]   # camera a 20 cm sotto la cima dell'oggetto, luci accese
$UW_YOLO_PYTHON sim/tools/eval_views.py lit --model yolo26m.pt                              # tabella per classe e distanza
```

**Misurato** (2026-11-27, linus): `yolo26m`, conf 0,25, camera di fianco con le Lumen accese. Colpi su viste a 2 / 3 / 4 / 6 / 8 m (4 viste per distanza).

| Classe | Acqua limpida | `--preset turbid` (visibilità 5,8 m) | `--preset murky` (2,5 m) |
|---|---|---|---|
| person (il sub) | 4 4 4 4 3 | 4 4 2 0 0 | 2 0 0 0 0 |
| bicycle | 4 4 4 4 4 | 4 4 4 0 0 | 4 0 0 0 0 |
| chair | 4 4 4 4 4 | 4 4 4 0 0 | 4 0 0 0 0 |
| suitcase | 4 4 4 4 2 | 4 4 2 0 0 | 2 0 0 0 0 |
| bottle | 3 4 4 0 0 | 4 3 1 0 0 | 2 0 0 0 0 |
| sports ball | 4 4 3 1 1 | 4 4 0 0 0 | 0 0 0 0 0 |
| boat (la canoa) | 2 2 1 1 3 | 1 0 0 0 0 | 0 0 0 0 0 |
| backpack | 0 0 0 0 0 (preso per *suitcase*) | 0 | 0 |

Cosa se ne ricava:
- **Il modello conta più delle luci.** In acqua limpida `yolo26n` (il default del detector) trova bici e sedia sempre, il sub una volta su due (lo scambia per un *bird*), e il resto poco: valigia 3/20, bottiglia 1/18. `yolo26m` porta sub, valigia, bottiglia e pallone ai livelli della tabella. Per la vasca usa `--model yolo26m.pt` (`assets/models/`).
- **Meglio di lato che dall'alto.** Con la camera 1 m sopra l'oggetto, cioè guardando in giù di 20–30°, la canoa e la bottiglia quasi spariscono. I dataset COCO sono foto prese all'altezza degli occhi.
- **Le Lumen aiutano poco**: +1 colpo sulla canoa, +2 sul pallone.
- **La torbidità decide la distanza.** Con l'acqua torbida si riconosce fino a 3–4 m, con quella molto torbida solo a 2 m. Oltre la visibilità non si vede niente, come sul ROV vero.
- **La canoa** viene letta spesso come *surfboard*, e la barca a remi come *airplane*.
- **Lo zaino non lo prende mai** (nessuno dei due modelli): è il candidato per un fine-tuning sui box di Replicator.

## Torbidità

Un solo parametro, `water.turbidity_per_m` (b_p, in 1/m): il coefficiente di diffusione delle particelle sospese, uguale nei tre canali, perché particelle molto più grandi della lunghezza d'onda diffondono tutti i colori allo stesso modo (`sim/camera_uw.py`).
- Si somma all'attenuazione del segnale diretto e a quella della luce diffusa.
- Sposta la luce diffusa di fondo dal blu dell'acqua limpida verso `water.turbidity_veil`, il colore della nuvola di particelle illuminata (grigio-verde, a occhio).

| | b_p [1/m] | un oggetto scuro si vede fino a |
|---|---|---|
| limpida (default) | 0 | ~52 m (la piscina è tutta visibile) |
| `--preset turbid` | 0,6 | ~5,8 m |
| `--preset murky` | 1,5 | ~2,5 m |

La visibilità è ln(50)/β_d nel verde, il canale che arriva più lontano: dove il contrasto di un oggetto scuro scende al 2 %.

Con acqua torbida, dalla superficie guardando dritto non si vede niente: il fondo è a quasi 5 m. Scendi o inclina la camera verso il basso.

Cosa non c'è: le lampade del ROV illuminano le particelle subito davanti alla camera, ed è l'effetto più tipico dell'acqua torbida (i "coni" e la neve). Serve il percorso della luce, che un post-processing non ha.

## Corrente

L'acqua può muoversi: una corrente orizzontale, uguale in tutta la vasca in x e y, che entra solo nella dinamica del veicolo (`vehicles/common/current.py`, `vehicles/common/dynamics.py`). Non si vede nell'immagine: niente particelle che scorrono.

**Il modello.** È quello di Fossen (2021, §10.3) per una corrente irrotazionale:
- massa aggiunta e smorzamento vedono la velocità **rispetto all'acqua**;
- massa e inerzia del corpo rigido vedono quella **rispetto al fondo**, che è anche quella da cui si integra la posizione.

Quindi, senza spinta, il ROV finisce per muoversi con l'acqua. Il DVL (bottom track) misura la velocità rispetto al fondo e vede la deriva, come quello vero. Ci sono due termini in più, che contano solo quando il ROV ruota o la corrente cambia:
- la corrente vista dal corpo che gira;
- la spinta dell'acqua che accelera (Froude-Krylov).

Senza il primo, un ROV fermo nell'acqua che ruota verrebbe "lanciato" fuori dalla sua particella d'acqua.

**I parametri** (`current:` in `sim/config/pool/pool.yaml`):

| Chiave | Cosa |
|---|---|
| `speed_mps` | velocità in superficie [m/s]; 0 = acqua ferma (il default) |
| `direction_deg` | **verso dove** scorre l'acqua, azimut ENU della vasca: 0 = +x, 90 = +y (come la prua di `vehicle.start`) |
| `profile` | `uniform`; `power` (legge 1/7 dal fondo, `power_exponent`); `linear` (`bottom_factor` sul fondo); `table` (`[[profondità, fattore], ...]`). Il fattore vale sempre 1 in superficie |
| `gust.sigma_mps`, `gust.dir_sigma_deg`, `gust.time_s` | raffiche su velocità e direzione: uno spettro casuale fisso (sei sinusoidi), deterministico per un dato `seed` |

**Preset** (gruppo `current`, si combinano con quelli dell'acqua):

```bash
python -m uw pool --preset light                  # 0,10 m/s verso +y, uniforme
python -m uw pool --preset strong --preset turbid  # 0,40 m/s verso +x
python -m uw pool --preset gusty                   # 0,25 ± 0,08 m/s verso +x, ± 15°, profilo 1/7
python -m uw pool --set current.speed_mps=0.3 --set current.direction_deg=45
```

La corrente vale anche per la fisica da sola (`python -m uw py -m vehicles.common.physics_proc --preset strong`), che la scrive nella riga di log ogni 2 s ("water … m/s").

**A simulazione avviata** si cambia con il canale di controllo, senza riavviare niente (vedi sotto). Il passaggio dal vecchio valore al nuovo è una rampa smoothstep di `--ramp` secondi, contati nel tempo simulato.

## Canale di controllo (`simctl`)

Il processo della fisica (`uw pool`, oppure `vehicles.common.physics_proc` da solo) ascolta su **TCP 9020**. Il protocollo è `uwsim/1`: JSON una riga per richiesta, solo stdlib (`vehicles/common/simctl.py`, client `vehicles/common/simctl_client.py`).
- **Su linus** ascolta su `127.0.0.1` e sul bridge docker `172.31.250.1`, da dove lo raggiunge il container ROS.
- **Sulla Work** ascolta solo sul loopback, che WSL vede in modalità mirrored; su Windows 10 anche sull'indirizzo di Windows nella rete NAT di WSL.

```bash
python3 sim/tools/simctl.py hello                                   # versione, vasca, corrente, dispositivi, SITL vivo?
python3 sim/tools/simctl.py current --speed 0.3 --dir 90 --ramp 3   # corrente dal vivo
python3 sim/tools/simctl.py still --ramp 2                          # acqua ferma
python3 sim/tools/simctl.py stream --rate 5                         # posizione vera, velocità sul fondo e dell'acqua
python3 sim/tools/simctl.py reposition 5 5                          # sposta il ROV in orizzontale
python3 sim/tools/simctl.py device a50 acoustic_enabled=false       # spegne il ping dell'A50 (dropout)
python3 sim/tools/simctl.py stats                                   # tempo di passo p50/p95/max, pacchetti, stalli
```

- **`reposition` è solo orizzontale.** Profondità e assetto restano, velocità e spinte vanno a zero, così baro, bussola, giroscopi e DVL non vedono niente e l'EKF di ArduSub non se ne accorge. Il target di POSHOLD però è in coordinate EKF: riposiziona in ALT_HOLD, non in POSHOLD.
- **Niente cambio di DVL, vasca o veicolo a runtime.** Cambierebbero porte, estensioni e parametri di ArduSub: per quelli si riavviano fisica e SITL insieme.
- `pool_smoke.py --dvl --current 0.3 [--current-dir 0]` usa il canale per accendere la corrente mentre POSHOLD tiene il posto.

**Misurato** (linus): con uno stream a 50 Hz aperto per 10 minuti la fisica tiene 400 pacchetti/s, nessuno stallo, tempo di passo p50 0,33 ms, p95 0,41 ms, max 1,3 ms.

**Senza corrente il modello è identico bit per bit a prima.** Lo verifica `tests/rov/test_current.py` con un golden scritto dal codice precedente.

**Costo:** circa 50 µs a passo in più (100 con raffiche e profilo), su 250. A 400 Hz sono 2–4 % di un core.

**Misurato** (2026-11-27, linus, fisica da sola + SITL + estensione DVL; la corrente accesa dal vivo con `simctl`):

| Cosa | Valore |
|---|---|
| ROV disarmato in superficie, corrente 0,20 m/s verso +y | deriva a 0,200 m/s, in direzione +y |
| `pool_smoke.py --dvl` con acqua ferma | 18/18 (identico a prima) |
| POSHOLD (A50), corrente 0,30 m/s di traverso accesa in 3 s | picco 12,6 cm, poi entro 2,0 cm dal punto negli ultimi 10 s su 30 |
| Lo stesso, 10 s dopo aver fermato l'acqua | 13,7 cm dal punto: l'integratore di POSHOLD spinge ancora contro la corrente che non c'è più |

## Il DVL

Un Water Linked DVL A50 sotto la Heavy, a 0,14 m sotto il baricentro, rivolto in basso. Sono tre pezzi:

1. **Il sensore** (`vehicles/common/dvl.py`, `docs/dvl.md`): lo stesso modello della vasca del gas.
   - Quattro fasci a 22,5°, aggancio al fondo con il rapporto segnale/rumore, rumore, bias lento, fattore di scala.
   - I fasci colpiscono la geometria della piscina (`physics/pool_geometry.py`): fondo, pareti, scaletta, oggetti. Sono la stessa lista di solidi della scena USD, così quello che vede la camera e quello che misura il DVL non possono divergere.
   - Le pareti fermano i fasci. Vicino a una parete un fascio la colpisce di striscio, l'eco è debole e il DVL può perdere l'aggancio, come quello vero. Lo stesso succede sul tubo.
2. **Il dispositivo in rete** (`vehicles/common/a50.py`), dentro il processo della fisica.
   - Protocollo JSON di Water Linked `json_v3.3` su TCP 16171: report di velocità, dead reckoning `position_local` a 5 Hz, comandi (`get_config`, `set_config`, `reset_dead_reckoning`, `trigger_ping`, …).
   - L'API HTTP che l'estensione interroga, sulla porta 8061 perché la 80 su linus è occupata.
   - Timestamp in tempo Unix, come il dispositivo vero.
3. **L'estensione DVL di BlueOS**, la stessa del ROV vero (`bluerobotics/blueos-water-linked-dvl:v1.0.11`), senza modifiche.
   - Legge il DVL e manda ad ArduSub `VISION_POSITION_DELTA`, l'altitudine come rangefinder e l'origine EKF.
   - Sul ROV vero raggiunge BlueOS come `host.docker.internal`. Qui al suo posto c'è `dvl-gateway` (un nginx, `deploy/docker/pool/dvl_gateway.conf.template`), per due motivi: il BlueOS locale non ha il socket docker per le estensioni, e cable_guy è spento (gestirebbe la rete dell'host), mentre l'estensione lo aspetta all'avvio.
   - Il gateway inoltra mavlink2rest a BlueOS, risponde al posto di cable_guy e serve la pagina dell'estensione su `http://172.31.250.3`.
   - Sulla Work (profilo `work`) l'estensione gira in rete host accanto a BlueOS (servizio `dvl-host`, pagina su `http://localhost:9001`). Il gateway (`dvl-gateway-host`) resta da solo sulla rete bridge e da lì raggiunge BlueOS su 172.31.250.1. Su linus questa variante è stata provata con BlueOS locale: `pool_smoke.py --dvl` 18/18.

**Lato ArduSub** (`deploy/docker/ardusub_sitl/params/pool.parm`): EKF3 con posizione e velocità orizzontali dal DVL (`EK3_SRC1_POSXY/VELXY 6`), `VISO_TYPE 1`, `RNGFND1_TYPE 10`. Sono i valori che imposta l'estensione stessa, messi già come default perché `VISO_TYPE` vale solo dopo un riavvio. `pool_blueos_setup.py --dvl` fa quello che farebbe un operatore sulla pagina dell'estensione:
- carica i parametri "DVL";
- sceglie `POSITION_DELTA`;
- attiva il rangefinder;
- fissa l'origine EKF alla home di SITL.

**Un crash di SITL evitato: `SIM_FLOAT_EXCEPT 0`.** Il "set current position" dell'estensione manda `MAV_CMD_EXTERNAL_POSITION_ESTIMATE` con accuratezza e quota NaN. Lo fa apposta: ArduPilot legge NaN come "sconosciuto". SITL però per default si ferma alla prima eccezione floating point, e quel comando da solo abortiva ArduSub 4.5.7 (provato il 2026-11-26). Il controllore di volo vero non intercetta le eccezioni, quindi ora SITL si comporta come lui.

**Misurato** (2026-11-26, linus, `pool_smoke.py --dvl`, SITL riavviato con la fisica):

| Cosa | Valore |
|---|---|
| POSHOLD fermo per 10 s | 1–2 cm dal punto |
| Dopo 1 m di stick | tiene il nuovo posto entro 2–3 cm per 8 s |
| Posizione stimata da ArduSub dopo 1,1 m | 6–7 cm dalla vera |
| Report di velocità | 2 Hz a galla, fino a 15 Hz vicino al fondo |

L'errore della posizione stimata viene da due scale che si sommano:
- la velocità del suono del DVL, che parte da 1475 m/s mentre l'acqua a 27 °C ne ha circa 1500 (-1,8 %);
- il fattore di scala estratto per la corsa (±1 %).

Sul ROV vero la velocità del suono si imposta dalla pagina web dell'A50; qui con `set_config`.

**Ancora incerti** (UNVERIFIED in `sim/config/pool/pool.yaml`):
- come cala la frequenza dei report con l'altitudine. Water Linked pubblica solo l'intervallo 2–15 Hz, e la forma conta per la qualità di POSHOLD;
- il riferimento d'eco (`rssi_ref_dbm`);
- i materiali acustici della piscina;
- dove va montato il DVL sul ROV vero.

## Nucleus1000

Il secondo DVL del confronto: un Nortek Nucleus1000 (DVL a tre fasci, AHRS e INS nello stesso strumento) emulato nel processo della fisica come l'A50 (`vehicles/common/nucleus.py`). Lo leggono, senza modifiche, i tre client di Nortek:
- il driver Python `nucleus_driver` (1.7.0 e 1.7.8);
- l'estensione BlueOS `nortekgroup/blueos_nucleus:2.0.11`;
- il nodo ROS 2.

**Come è fatto.** È ricavato dal sorgente di quei client e dal manuale N3015-033; dettagli in `docs/dvl.md`.
- **Rete:** TCP 9000 con password (`nortek`), comandi ASCII o NMEA, un client alla volta; TCP 9002 solo dati.
- **Pacchetti:** AHRS 0xD2 a 20 Hz, bottom track 0xB4 e altimetro 0xAA sulla frequenza di trigger (8 Hz, un ping su quattro all'altimetro), INS 0xDC a 10 Hz.
- **Fasci:** il modello di `vehicles/common/dvl.py`, con tre fasci a 25° e tutti e tre necessari (config `nucleus:`; valori UNVERIFIED dove il datasheet non li dà).
- **AHRS:** l'assetto vero con rumore e un errore di prua lento.
- **INS:** integra la velocità sul fondo con l'assetto dell'AHRS, come lo strumento.

**Avvio** (al posto dell'A50, scenario C):

```bash
docker compose -f deploy/docker/pool/compose.yaml stop dvl                       # l'estensione Water Linked
SITL_PARAM_FILES=/opt/ardupilot/default_params/sub-6dof.parm,/params/pool.parm,/params/nucleus.parm SITL_WIPE=1 \
  BLUEOS_HOST=172.31.250.2 docker compose -f deploy/docker/pool/compose.yaml up -d --force-recreate sitl
BLUEOS_HOST=172.31.250.2 docker compose -f deploy/docker/pool/compose.yaml --profile blueos-local --profile nucleus up -d nucleus
python3 -m uw pool --preset nucleus           # oppure la fisica da sola: python3 -m vehicles.common.physics_proc --preset nucleus
python3 sim/tools/pool_blueos_setup.py --blueos http://127.0.0.1:28080 --rtsp rtsp://172.31.250.1:8654/rov --nucleus http://172.31.250.7
```

- **L'estensione di Nortek** si collega e parte da sola: compose le scrive `autoconnect` e `autostart`. La sua pagina è `http://172.31.250.7`.
  - Raggiunge BlueOS attraverso `dvl-gateway`, come l'estensione Water Linked. Il gateway ora risponde anche al controllo `info.connected` di cable_guy che lei fa.
  - Manda ad ArduSub `VISION_POSITION_DELTA` (circa 6 Hz), `VISION_POSITION_ESTIMATE` (10 Hz, dall'INS) e `DISTANCE_SENSOR`.
- **`nucleus.parm`** è la configurazione che il README di Nortek chiede all'operatore: posizione, velocità **e prua** dalla navigazione esterna (`EK3_SRC1_YAW 6`), la bussola come seconda sorgente di prua. Per questo SITL va riavviato con `WIPE=1`.
- **Per tornare all'A50:** fermare `nucleus`, ricreare `sitl` con i parametri di default e `SITL_WIPE=1`, poi rilanciare `dvl`.
- `--preset both_dvl` mette sul ROV entrambi i DVL, ciascuno con le sue porte e i suoi errori. Una sola estensione però deve alimentare ArduSub.

**Misurato** (2026-11-27, linus, fisica da sola + SITL + estensione Nortek, `pool_smoke.py --dvl --current 0.3`): **19/19**.

| Cosa | A50 | Nucleus1000 |
|---|---|---|
| Prua di ArduSub contro quella vera | +0,8° | +0,1° |
| POSHOLD fermo per 10 s | 5,9 cm | 0,8 cm |
| Dopo 1 m di stick, tenuta per 8 s | 4,9 cm | 2,0 cm |
| Navigazione stimata dopo ~1,1 m | 9,6 cm | 8,5 cm |
| POSHOLD con 0,30 m/s di traverso: picco | 12,6 cm | 14,9 cm |
| Lo stesso, negli ultimi 10 s su 30 | entro 2,0 cm | entro 9,8 cm |

Una prova per DVL: il confronto vero lo farà il banco (P9), con le ripetizioni.

**Corretto il 2026-11-30: i client dei DVL emulati non cadono più dopo un comando.** Il thread che manda i dati
mette un timeout di 1 s sul socket del client, e quel timeout valeva anche per la `recv` del thread che legge i
comandi: dopo un comando, un secondo di silenzio veniva preso per una chiusura e il client veniva staccato.
- L'estensione di Nortek manda due `UPDATEPOS` a ogni "set current position" (`pool_blueos_setup.py --nucleus` lo fa)
  e poi solo ascolta. Veniva staccata 1 s dopo, il flusso verso ArduSub si fermava, e l'EKF passava in "constant
  position mode": niente posizione, niente `LOCAL_POSITION_NED`.
- L'A50 aveva lo stesso difetto. L'estensione Water Linked, dopo l'avvio, non manda comandi, quindi non si vedeva.
- Ora un timeout in lettura vuol dire "ancora niente" (`tests/rov/test_a50.py`, `test_nucleus.py`).

## Station keeper ROS (M12 P8)

Un controllore nostro che tiene il ROV fermo sul posto, in alternativa a POSHOLD di ArduSub: `ros/src/station_keeper`
(README lì). Gira nell'estensione ROS 2 di BlueOS (`rov-sim` su linus; poi sulla Pi) accanto a MAVROS.
- **Come comanda.** ArduSub resta in ALT_HOLD: profondità e prua le tiene lui. Il keeper manda solo gli stick
  orizzontali (MANUAL_CONTROL a 20 Hz) attraverso MAVROS, come farebbe un pilota.
- **Cosa misura.** La posizione stimata da ArduSub (`/rov1/mavros/local_position/odom`: EKF3 con il DVL attraverso
  l'estensione BlueOS). Niente verità della simulazione nel controllo.
- **Il controllore** (`core.py`, senza ROS): un PID nel piano con i guadagni dal modello (20 kg, ω 1,0 rad/s, ζ 0,9),
  anti-windup, feed-forward della resistenza e la catena stick → forza di ArduSub invertita (guadagno del joystick,
  mixer, banda morta e curva dei T200).

**Il posto di pilota.** ArduSub prende gli stick solo dal sistema in `SYSID_MYGCS`: 255 è Cockpit, 254 è MAVROS del
keeper (non 1: il router di BlueOS 1.5 è già 1/191, vedi `ros/src/rov_bringup/README.md`).
- `mode neutral` o `hold`: prima gli stick neutri, poi `SYSID_MYGCS=254`. Da lì Cockpit non guida più, ma può sempre
  disarmare.
- `mode off`: prima `SYSID_MYGCS=255`, poi gli stick si fermano. Cockpit torna a guidare.
- Un solo mittente conta alla volta, quindi il failsafe dell'input del pilota (`FS_PILOT_INPUT`, disarmo dopo 3 s)
  resta acceso e prende anche un keeper che muore. Se muore con il posto preso, il ROV si disarma e Cockpit resta muto
  finché `SYSID_MYGCS` non torna a 255 (pagina parametri di BlueOS, o il keeper rilanciato: se lo trova ancora a 254 lo
  restituisce da solo).

**Avvio** (scenario C, `uw pool` o la fisica da sola già su):

```bash
python3 sim/tools/pool_blueos_setup.py --blueos http://127.0.0.1:28080 --rtsp rtsp://172.31.250.1:8654/rov \
    --dvl http://172.31.250.3 --mavros-endpoint 172.31.250.1:14555      # l'endpoint di BlueOS per MAVROS
docker compose -f deploy/docker/compose.rov-sim.yaml up -d             # l'estensione ROS 2
python -m uw deploy rov-sim --yes --start                              # MAVROS (control) + keeper, mode off
export ROS_DOMAIN_ID=73 FASTDDS_BUILTIN_TRANSPORTS=UDPv4               # dall'host di linus verso l'estensione
ros2 param set /rov1/station_keeper mode hold                          # in ALT_HOLD, armato
ros2 param set /rov1/station_keeper mode off                           # restituisce il posto a Cockpit
python3 sim/tools/keeper_smoke.py [--current 0.3 --current-dir 0] [--handover-s 1800]   # la prova completa
```

- `js_gain` del keeper deve valere quanto il guadagno del joystick di ArduSub: 0,5 all'avvio (`JS_GAIN_DEFAULT`), 1,0
  nel banco. I tasti del gamepad che lo cambiano in ArduSub il keeper non li vede. `keeper_smoke.py` lo allinea a
  `JS_GAIN_DEFAULT`.
- `pool.parm` ora manda `LOCAL_POSITION_NED` a BlueOS a 10 Hz (`SR0_POSITION 10`, prima 3).

**Due errori diversi.** `keeper_smoke.py` ne riporta due:
- quello del keeper: la posizione stimata contro il punto che ha preso;
- quello vero: la distanza reale dal punto di partenza, da simctl.

La differenza è la deriva della stima, cioè della navigazione stimata del DVL. È la stessa per POSHOLD, che usa lo
stesso EKF. Il banco (P9) le misura tutte e due per ogni prova.

**Misurato** (2026-11-30, linus, fisica da sola + SITL + estensione, keeper nell'estensione rov-sim,
`keeper_smoke.py`, vasca 50 × 25 al centro, 2 m di profondità; corrente 0,30 m/s di traverso, accesa in 3 s):

| Cosa | A50 | Nucleus1000 |
|---|---|---|
| Acqua ferma, 30 s: errore del keeper sulla stima (RMS) | 1,2 cm | 0,9 cm |
| Lo stesso, errore vero (RMS / max) | 2,9 / 4,4 cm | 5,2 / 8,1 cm |
| Corrente 0,30 m/s di traverso: picco sulla stima / vero | 27,7 / 32,2 cm | 31,1 / 34,6 cm |
| Lo stesso, a regime (ultimi 30 s su 60), RMS sulla stima | 1,3 cm | 1,0 cm |
| Lo stesso, RMS vero | 14,2 cm | 17,9 cm |
| Deriva della stima dalla verità, 2 minuti di hold | 22,6 cm | 21,3 cm |
| Il posto restituito a Cockpit, ancora armato | sì | sì |

Guadagno del joystick 0,5 con l'A50 (default), 1,0 con il Nucleus (SITL con `bench.parm`).

**Passaggio di comando per 30 minuti** (`keeper_smoke.py --handover-s 1800`, A50): il keeper alterna hold e off ogni
30 s, mentre un finto Cockpit (pymavlink, GCS 255/190) manda i suoi stick a 25 Hz per tutto il tempo. Risultato: 57
passaggi, mai un disarmo. La prova con il vero Cockpit e il gamepad resta da fare.

- Il keeper tiene la sua stima entro 1–2 cm, anche a regime nella corrente: l'integratore e il feed-forward fanno il
  loro lavoro.
- L'errore vero è dominato dalla deriva della stima, circa 2 mm/s da fermo con tutti e due i DVL (21–23 cm in 2
  minuti), che il keeper non può vedere. È il bias lento del modello dei DVL (`bias_sigma_mps` 1 mm/s,
  `bias_time_s` 120 s in `pool.yaml`, valori non verificati) integrato dall'EKF.
- Il picco all'accensione della corrente (28 cm sulla stima, con il guadagno del joystick a 0,5) è più alto di quello
  di POSHOLD (12,6 cm): un keeper più rigido (ω 1,3) lo dimezza nel modello. Il confronto vero è del banco.

## Costo computazionale (M12 P7)

Quanto costa ogni pezzo dello stack, una volta al secondo, in tre posti: una pagina web, Foxglove e Cockpit.

```
 uw pool (render) ─┐ UDP 9021, uwmetrics/1, 1 Hz          ┌─> http://<host sim>:9022/      tabella + sparkline (IFrame di Cockpit)
 fisica ───────────┤                                       ├─> http://<host sim>:9022/json  ─> cost_monitor (estensione / Pi)
 cost_monitor ─────┘ (il costo della macchina ROS)         │        └─> /sim/cost/** in ROS ─> Foxglove ws://<macchina ROS>:8766
                     sim/tools/costprobe.py (host sim) ────┤
 container docker ── cgroup v2 (cpu.stat, memory.current) ─┤
 GPU ─────────────── NVML (utilizzo, VRAM per processo) ───┘──> NAMED_VALUE_FLOAT via mavlink2rest ─> Cockpit
```

- **Chi misura.**
  - `uw pool` e la fisica mandano i propri numeri (`uw/metrics.py`): fps, tempi di render, acqua e loop, video,
    pacchetti/s, tempo di passo p95, stalli, report dei DVL, più CPU e RSS del processo. Li manda un thread a 1 Hz,
    mai quello della fisica o del render.
  - La sonda (`sim/tools/costprobe.py`, sull'host della simulazione) legge i container dai loro cgroup (nomi da
    `docker ps` ogni 10 s), la GPU con NVML (la VRAM di ogni processo va al suo container), l'host da `/proc`, e se
    stessa.
  - `ros/src/cost_monitor`, nell'estensione e poi sulla Pi, aggiunge la macchina su cui gira (`ros_host`).
- **CPU** in % di un core (100 = un core pieno), come `docker stats`.

**Avvio:**

```bash
python3 sim/tools/costprobe.py --blueos http://127.0.0.1:28080       # pagina su :9022, valori a Cockpit
python -m uw deploy rov-sim --yes --start                             # cost_monitor + Foxglove bridge su 8766
```

- **Foxglove.** *Open connection* → `ws://<macchina ROS>:8766` (su linus `ws://localhost:8766`; la 8765 dell'host è
  già occupata). Poi *Import layout* da `sim/config/foxglove/`:
  - `cost.json`: CPU, memoria, GPU, simulatore, diagnostica;
  - `pool_ops.json`: errore del keeper, EKF, stato, costo;
  - `bench.json`: stick, forze e integratore del keeper.
- **Cockpit.** Due strade:
  - widget *IFrame* con `http://<host sim>:9022/`;
  - una decina di `NAMED_VALUE_FLOAT` (`cpu_host`, `gpu_util`, `vram_mb`, `fps`, `render_ms`, `phys_hz`,
    `phys_p95`, `cpu_sitl`, `cpu_blueos`, `cpu_ros`, `ram_host`), mandati a mavlink2rest con l'header del
    veicolo (1/98). Entrano nello stato di mavlink2rest, che è quello che Cockpit legge.

**Misurato** (2026-11-30, linus: `uw pool` headless, A50, BlueOS locale, estensione rov-sim con keeper e
cost_monitor):

| Cosa | Valore |
|---|---|
| Componenti aggiornati a 1 Hz | 13: `pool`, `physics`, i 7 container (Isaac, SITL, BlueOS, estensione DVL, gateway, mediamtx, estensione ROS), `gpu`, `host`, `ros_host`, `costprobe` |
| CPU dei container contro `docker stats`, stesse finestre | entro ±7 % |
| VRAM contro `nvidia-smi` | uguale (4620 contro 4621 MB). NVML v2: "used" senza la memoria riservata dal driver; la v1 dava il 30 % in più |
| VRAM del container di Isaac | 3,27 GB, attribuita dal PID |
| Costo della sonda / di cost_monitor / del bridge Foxglove (in % di un core, su 60 s) | 0,53 / 0,40 / 0,15 % |
| `uw pool` | 30 fps, render 6,9 ms, acqua 1,6 ms |
| Fisica | 400 pacchetti/s, passo p95 0,39 ms |
| `NAMED_VALUE_FLOAT` in mavlink2rest | presenti, circa 9 Hz complessivi (11 nomi a 1 Hz) |

- **In Cockpit non è ancora provato:** non c'era un Cockpit aperto. Da verificare che i widget MAVLink di Cockpit 1.19
  mostrino quei nomi; se no, resta il widget IFrame con la pagina.
- **La Work non è provata.** Lì `uw pool` gira nativo su Windows: manda le metriche a `127.0.0.1:9021`, che con la
  rete mirrored è la sonda in WSL, e la GPU la misura lui stesso (NVML), perché da WSL non si vede.

## Banco di station keeping 2 × 2 (M12 P9)

Confronta i due controllori (POSHOLD di ArduSub e il keeper ROS) con i due DVL (A50 e Nucleus1000) sotto correnti di
velocità e direzione diverse. Gira dall'host della simulazione: `sim/tools/bench.py`.

```bash
python3 sim/tools/bench.py plan --grid smoke                         # le prove, senza far niente
python3 sim/tools/bench.py session --grid smoke                      # circa 15 min
python3 sim/tools/bench.py session --grid station_keeping            # circa 3,7 h; --resume output/bench/<dir>
python3 sim/tools/bench.py report output/bench/<dir>                 # rifà tabelle e grafici
```

**Cosa deve essere già su.** Lo stack dello scenario C (BlueOS locale, `blueos-local`) e l'estensione ROS rov-sim con
MAVROS in controllo e il keeper (`uw deploy rov-sim --start`). La fisica no: la gestisce il banco, e se ne trova una
accesa si ferma (`--keep-physics` per usare quella).

**Un blocco per DVL**, nell'ordine che la trappola dell'EKF richiede:
1. riavvia la fisica senza Isaac con il preset del DVL (`python -m uw py -m vehicles.common.physics_proc
   [--preset nucleus]`);
2. ricrea SITL con l'eeprom cancellata e i parametri del banco: `pool.parm`, `nucleus.parm` per il Nucleus, e
   `bench.parm`, che mette `JS_GAIN_DEFAULT 1.0`;
3. lascia accesa solo l'estensione BlueOS di quel DVL;
4. configura BlueOS (`pool_blueos_setup.py --dvl | --nucleus --mavros-endpoint`);
5. fa i controlli: prua di ArduSub su quella vera entro 3° per 5 s, DVL agganciato, keeper vivo e al posto di
   pilota.

**Una prova** (controllore × velocità × direzione rispetto alla prua × ripetizione):
1. **Reset:** acqua ferma, ALT_HOLD, keeper in neutral, ROV al centro della vasca alla profondità del banco
   (`reposition` di simctl, solo orizzontale), |v| < 2 cm/s.
2. **Aggancio:** POSHOLD con il keeper in neutral, oppure il keeper in hold. Così gli stick arrivano dalla stessa
   fonte in tutte e due le celle.
3. **Sequenza:** `base_s` di acqua ferma, la corrente con una rampa di `ramp_s`, `hold_s` di corrente, poi la
   corrente spenta e `recovery_s` di recupero.
4. **Abort** se il ROV va oltre 2,5 m dal punto, se spinge il limite morbido, o se cambiano il modo o l'armamento.

La direzione è rispetto alla prua: 0 = da poppa, 90 = da sinistra, 180 = di prua.

**Le metriche** (`sim/tools/bench_metrics.py`, numpy) vengono dalla verità di simctl a 50 Hz:
- errore orizzontale RMS, massimo e p95 per finestra, con l'offset a regime lungo e attraverso la corrente;
- tempo di assestamento;
- errore di prua e di profondità;
- sforzo: Σ|T| dt e Σ|T|^1,5 dt;
- saturazione;
- **deriva della stima** dalla verità: è ciò che separa il DVL dal controllo, perché l'EKF è lo stesso per i due
  controllori;
- aggancio del DVL.

**Uscita:** `output/bench/<UTC>_<git>/`, con dentro:
- `session.json`;
- `trials.csv`, una riga per prova, scritta appena la prova finisce: `--resume` riparte da lì;
- `series/<prova>.csv.gz`;
- `plots/` (heatmap velocità × direzione, polari, barre a 0,25 e 0,4 m/s);
- `report.md`.

**Misurato** (2026-11-30, linus, `--grid smoke`, una sessione da sola dall'inizio al report: **10,5 minuti**, 8 prove
su 8):

| Controllore | DVL | Corrente | RMS a regime | Picco | Deriva della stima |
|---|---|---|---|---|---|
| POSHOLD | A50 | ferma | 6,0 cm | 6,9 cm | 10,2 cm |
| keeper | A50 | ferma | 7,6 cm | 8,9 cm | 8,0 cm |
| POSHOLD | A50 | 0,3 m/s da sinistra | 7,5 cm | 10,3 cm | 16,5 cm |
| keeper | A50 | 0,3 m/s da sinistra | 5,4 cm | 31,2 cm | 9,9 cm |
| POSHOLD | Nucleus1000 | ferma | 11,7 cm | 14,9 cm | 17,7 cm |
| keeper | Nucleus1000 | ferma | 4,9 cm | 5,9 cm | 5,2 cm |
| POSHOLD | Nucleus1000 | 0,3 m/s da sinistra | 9,1 cm | 18,1 cm | 7,8 cm |
| keeper | Nucleus1000 | 0,3 m/s da sinistra | 7,5 cm | 28,9 cm | 3,4 cm |

- Una prova per cella: le differenze a regime sono dentro la deriva della stima, che vale 3–18 cm per prova.
- Quello che si vede già è il picco all'accensione della corrente: il keeper (ω 1,0 rad/s) arriva a circa 30 cm,
  POSHOLD a 10–18 cm.
- Il confronto vero lo fa la griglia completa, con le ripetizioni.

Due correzioni venute fuori facendo girare il banco:
- **Il reset.** ALT_HOLD tiene la profondità di ArduSub, il cui zero è il baro calibrato con il ROV a galla. La
  profondità vera si ferma qualche cm sopra il target, quindi il reset ora chiede "fermo e vicino", non "entro 5 cm".
- **Il keeper dopo un riavvio di SITL.** Dopo il riavvio il keeper credeva di avere ancora il posto di pilota (il
  riavvio dura meno del timeout di 10 s di MAVROS). Ora a ogni blocco il banco lo mette in off e poi in neutral.

## Riconoscimento con YOLO

`ros/src/yolo_detector` fa girare un modello Ultralytics sulla camera di bordo, sull'host con ROS 2 Jazzy. Legge lo stesso stream H.264 che BlueOS passa a Cockpit (`rtsp://127.0.0.1:8654/rov`), quindi:
- la simulazione non cambia e non le serve ROS;
- il detector vede gli artefatti dell'encoder e il ritardo della rete, come sul ROV vero;
- sul ROV vero cambia solo `--source` (lo stream RTSP di BlueOS).

**Il Python.** Serve un Python 3.12 con Ultralytics e torch CUDA, separato da quello di sistema: `ros/src/yolo_detector/requirements.txt`.
- Su linus c'è già: `export UW_YOLO_PYTHON=/HDD2T/dev_ws/py_venv/bin/python`.
- Altrove: `python3 -m venv ~/.cache/uw_yolo/venv && ~/.cache/uw_yolo/venv/bin/pip install -r ros/src/yolo_detector/requirements.txt` (circa 5 GB, per torch). `run.sh` lo usa da solo.
- numpy resta sotto la 2: rclpy di Jazzy è compilato con numpy 1.26.

**Avvio**, con `uw pool` già partito:
```bash
ros/src/yolo_detector/run.sh                                                # COCO yolo26n, topic ROS sul dominio 73
ros/src/yolo_detector/run.sh --video-out rtsp://127.0.0.1:8654/rov_yolo     # + l'overlay nel browser: http://localhost:8889/rov_yolo
ros/src/yolo_detector/run.sh --track --publish-camera                       # id di tracking, e la camera come topic ROS
ros/src/yolo_detector/run.sh --no-ros --source video.mp4 --video-out out.mp4   # offline, senza ROS: ogni fotogramma
```
- **Topic** (dominio `UW_ROS_DOMAIN_ID`, default 73): `/rov1/perception/camera/detections` (`vision_msgs/Detection2DArray`: box in pixel, `class_id` = nome della classe, `id` = id di tracking con `--track`) e `/rov1/perception/camera/overlay` (l'immagine annotata, per `rqt_image_view`).
- **In Cockpit** (non provato): in BlueOS aggiungi `rtsp://172.31.250.1:8654/rov_yolo` come secondo stream "Redirect", come quello della camera.
- **Il modello:** `--model` accetta un percorso o un nome. Un nome viene cercato in `assets/models/` (fuori da git), dove Ultralytics lo scarica la prima volta. Vanno bene `.pt`, `.onnx` e `.engine`, nei task detect, segment e pose.
- **Le installazioni automatiche di Ultralytics sono spente:** un pacchetto che manca è un errore, non un `pip install` a metà corsa.
- Tutte le opzioni: `ros/src/yolo_detector/run.sh --help`.

**Cosa riconosce.** Dal 2026-11-27 in vasca ci sono gli oggetti COCO: vedi "Oggetti COCO" sopra, con le misure per classe. In breve: con `--model yolo26m.pt` sei classi su otto si riconoscono bene in acqua limpida: fino a 4 m bottiglia e pallone, fino a 8 m sub, bici, sedia e valigia. La canoa si riconosce a fatica, lo zaino mai. Sulla vasca nuda (pipe, blocco, scacchiera, scaletta) un modello COCO non trova niente. Per quella le strade sono due:
- **Prompt di testo, senza addestramento:** `--model yoloe-26s-seg.pt --prompts "pipe,concrete block,checkerboard,ladder"`. Serve il CLIP di Ultralytics: `$UW_YOLO_PYTHON -m pip install git+https://github.com/ultralytics/CLIP.git` (non ancora installato nel venv di linus, quindi non provato). Il modello YOLOE "prompt-free" (`-pf`) sulla piscina dà solo etichette a caso.
- **Un modello addestrato sulla piscina:** le etichette le dà la simulazione (i box 2-D di Replicator) e poi si fa un fine-tuning di YOLO. Non ancora fatto.

**Misurato** (2026-11-26, linus, RTX 3080 secondo `nvidia-smi`, accanto a `uw pool --preset turbid` in esecuzione):

| Cosa | Valore |
|---|---|
| Frame elaborati | 30 fps su 30 (stream della vasca) |
| Inferenza `yolo26n` 1280×720 → 640 | 13–15 ms |
| Latenza dalla decodifica alla pubblicazione | 22–24 ms (non comprende encoder e stream della vasca) |

## Porte

| Dove | Porta | Cosa |
|---|---|---|
| macchina sim | UDP 9002 (loopback) | fisica ← ArduSub SITL (JSON) |
| macchina sim | UDP 14560 (loopback) | SITL → strumenti locali (`pool_smoke.py`, un QGC) |
| macchina sim | TCP 8654 | RTSP di mediamtx (solo TCP); 8889 è il viewer WebRTC di mediamtx per un controllo veloce |
| macchina sim | TCP 16171, TCP 8061 | il DVL A50 emulato: protocollo JSON e API HTTP (la 80 del dispositivo vero) |
| linus, scenario C | 172.31.250.3:80 | `dvl-gateway`: la pagina dell'estensione DVL |
| Work, scenario B | TCP 9001 | la pagina dell'estensione DVL (`dvl-host`) |
| macchina sim | TCP 127.0.0.1:9997 | API di mediamtx: la camera sta pubblicando? (`stack.sh status`) |
| macchina sim | TCP 9020 | canale di controllo della simulazione (`sim/tools/simctl.py`): loopback, e su linus anche 172.31.250.1 |
| macchina sim | TCP 9000, TCP 9002 | il Nucleus1000 emulato (`--preset nucleus`): comandi con password, solo dati |
| linus | 172.31.250.7:80 | la pagina dell'estensione Nortek (profilo `nucleus`) |
| BlueOS | UDP 14551 | MAVLink da SITL (master della board Manual) |
| BlueOS | TCP 80, 6020, 6021; UDP 3478 + WebRTC | UI, camera manager, segnalazione e media WebRTC per Cockpit |
| BlueOS | UDP 14550 | "GCS Server Link" di BlueOS: un QGC si collega qui |
| macchina ROS (linus o la Pi) | UDP 14555 | MAVROS ← l'endpoint `uw-ros-mavros` di BlueOS (udpout, `pool_blueos_setup.py --mavros-endpoint`) |
| macchina sim | UDP 9021 | metriche `uwmetrics/1` verso `costprobe.py` (da `uw pool`, dalla fisica, da `cost_monitor`) |
| macchina sim | TCP 9022 | la pagina dei costi di `costprobe.py` (`/` per l'IFrame di Cockpit, `/json`) |
| macchina ROS (linus o la Pi) | TCP 8766 | Foxglove bridge di `cost_monitor` (la 8765 su linus è occupata) |

## Prestazioni misurate (linus, RTX 5050 8 GB, 2026-11-25)

Misure con 1280×720, profilo `linus`:

| Cosa | Valore |
|---|---|
| Stream | **30,0 fps** costanti |
| Render | 7 ms a fotogramma |
| Post-processing dell'acqua | 1,7 ms |
| Fisica | 400 pacchetti/s, 0 stalli |
| Video | 2 fotogrammi persi su 3288 |
| VRAM | picco 2,4 GB del processo |

Le leve che contano, misurate:
- **DLSS invece di DLAA:** 55 → 8 ms.
- **Un solo rimbalzo di rifrazione invece di due:** 31 → 8,5 ms con la superficie in vista, per 0,2/255 di differenza media nell'immagine.
- **Riflessi spenti sul profilo linus:** 26 → 38 fps limitati dalla GPU, per 1/255 di differenza.

Sulla Work restano accesi (profilo `workstation`).

## Cosa è simulato e cosa no

**Simulato:**
- dinamica Fossen 6-DOF della Heavy da von Benzon et al. 2022, Tab. A1 (misurati sulla Heavy: 13,5 kg, ∇ 0,0134 m³);
- otto T200 con banda morta e asimmetria;
- galleggiamento parziale in superficie: il ROV galleggia con il tetto appena fuori;
- pareti e fondo come limite morbido;
- camera con tilt e luci comandati da ArduSub;
- l'acqua sull'immagine: attenuazione e luce diffusa per canale, in funzione della distanza, con la torbidità regolabile.
- la corrente d'acqua nella dinamica (Fossen, velocità relativa all'acqua), con profilo in profondità e raffiche.

**Non simulato:**
- collisioni con scaletta e oggetti;
- caustiche e coni di luce nell'acqua;
- la luce delle lampade attenuata nel tragitto verso l'oggetto (solo quello verso la camera);
- la distorsione del dome;
- il cavo ombelicale.

**Correzioni fatte in M11**, che valgono anche per l'HIL della room9 (`docs/ros_hil.md` §6.3):
- La mappa dei motori ora è quella di ArduSub. Prima 6 motori su 8 della Heavy e entrambi i verticali della versione a 6 avevano il verso sbagliato: stick su → il ROV scendeva.
- L'integratore RK4 bloccava la prua quando passava per 180° (sud).

**Il sensore di profondità di SITL era troppo rumoroso.** SITL aggiunge `SIM_BARn_RND` metri di rumore uniforme alla quota prima di convertirla in pressione d'acqua. Il default 0,2 significa ±20 cm di profondità (±20 mbar), mentre un Bar30 risolve 2 mm. Con quel rumore:
- ALT_HOLD oscillava di 5–17 cm picco-picco. Prima lo attribuivamo alla banda morta dei T200, ma era il rumore;
- la calibrazione della pressione a terra all'avvio poteva sbagliare fino a mezzo metro. Visto il 2026-11-26: Cockpit segnava 0,64 m con il ROV a 0,12 m.

`pool.parm` ora mette 0,005 m (stessa classe del Bar30). Misurato con `pool_smoke.py --dvl`: ALT_HOLD tiene **1 cm picco-picco**, e la profondità di ArduSub è entro 3 cm da quella vera.

## Da verificare (non ancora provato)

Tutto lo scenario B, con la tabella di verifica di [deploy/hil/windows/pool/README.md](../deploy/hil/windows/pool/README.md) (§4). In particolare:

- BlueOS in WSL2 con la rete mirrored sulla Work, e Cockpit con il video WebRTC e il gamepad. Sono state verificate su linus, con un BlueOS 1.5.0-beta.43 isolato:
  - la board Manual;
  - il MAVLink fino a mavlink2rest;
  - lo stream Redirect decodificato dalla camera manager.
- Lo scenario B: loopback mirrored tra WSL e Windows per la fisica e l'RTSP.
- Il `run_pool.bat` nativo e il profilo `workstation`.
- Il DVL sulla Work. L'estensione dallo store di BlueOS si bloccherebbe: aspetta cable_guy, che lì è spento. Per questo il profilo `work` ha `dvl-host` e `dvl-gateway-host`. La variante è provata su linus, ma non ancora sulla Work: restano da vedere la rete bridge docker con la rete mirrored e il TCP verso l'A50 su Windows.
