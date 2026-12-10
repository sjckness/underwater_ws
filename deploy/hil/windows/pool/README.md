# Vasca prove sulla Work (scenario B): installazione, avvio, verifica

Tutta la simulazione M11 sulla Work, senza Thor e senza hardware: Isaac, la fisica, ArduSub SITL, BlueOS, il DVL emulato con la sua estensione, Cockpit e il gamepad. Il quadro generale e il perché delle scelte sono in [docs/pool.md](../../../../docs/pool.md); qui ci sono solo i passi per la Work.

È scritto anche per Claude Code lanciato sulla Work: i passi sono in ordine, ognuno con il risultato atteso.

**Regola.** Sulla Work non si fa commit: solo `git pull`. Se per far funzionare qualcosa serve cambiare un file, lo si cambia in locale e si prova. Poi si annotano la modifica (`git diff`) e il motivo in `output/pool/work_notes.md`, che non va in git, e si porta tutto su linus (vedi §6).

## 0. Il modo veloce: `install.bat`, poi `pool.bat`

**PC nuovo: doppio clic su `install.bat`** (dentro il repo, oppure il solo file: scarica il resto da GitHub). Serve Windows 11, oppure Windows 10 21H2 o 22H2 aggiornato (build 1904x.2311 o successiva, `winver` la mostra), con la virtualizzazione attiva nel BIOS. Installa, saltando quello che c'è già:

1. Git e, se manca, il repo in `%USERPROFILE%\underwater_ws`. Tutti i programmi scaricati hanno versione fissa e sha256 verificato;
2. Python 3.11 e un ambiente leggero in `%LOCALAPPDATA%\uw\env` (numpy e PyYAML: alla fisica basta questo);
3. Cockpit 1.19.0;
4. le icone sul desktop: *Vasca prove* (`pool.bat`) e *HIL Raspberry* (`hil.bat`);
5. WSL. Se era spento **il PC va riavviato**, e al login l'installazione riprende da sola;
6. Ubuntu-24.04 in WSL con un utente suo, senza domande, poi Docker e le immagini (circa 2 GB).

Opzioni: `-Isaac` installa anche Isaac Sim 5.1 (GPU NVIDIA RTX, circa 30 GB), `-Check` dice solo cosa manca, `-NoCockpit`, `-NoShortcuts`. Il registro è in `%LOCALAPPDATA%\uw\install.log`.

**Senza Isaac** (`pool.bat --no-isaac`, oppure in automatico se non c'è un ambiente Isaac): la fisica gira da sola sul Python leggero. ArduSub, BlueOS, il DVL e Cockpit vedono lo stesso veicolo, ma manca la camera. Non serve la GPU.

**La prova automatica:** `pool.bat --test` porta su tutto senza Isaac, configura BlueOS e il DVL, controlla ogni collegamento e fa volare il veicolo (18 controlli). Esce con 0 solo se passa tutto; i log sono in `output\pool\test`.

**L'HIL con la Raspberry:** `hil.bat`, descritto in [docs/HIL_PI.md](../../../../docs/HIL_PI.md), "Da Windows".

### `pool.bat`

Dalla radice del repo, doppio clic su **`pool.bat`** (o da CMD `pool.bat`, `pool.bat --gui`). Fa da solo tutto quello che c'è nei §2 e §3, e ogni passo solo se serve, così dalla seconda volta parte subito:

1. **Fine riga:** i file che WSL legge devono avere LF. Se il checkout è pulito, li riscrive.
2. **WSL 2 e `.wslconfig`:** aggiunge solo le chiavi dell'esempio che mancano (`wslconfig.example`, su Windows 10 `wslconfig.win10.example`), tenendo una copia `.wslconfig.bak`, poi fa `wsl --shutdown`. Un `networkingMode=nat` scelto da te resta. Con gli altri modi si ferma, perché valgono per tutte le distro e la scelta è tua.
3. **La distro Ubuntu-24.04:** se manca la installa con l'utente `uw`, senza domande (`provision_wsl.sh`). Una distro che c'era già resta com'è.
4. **Docker e systemd in WSL:** lancia `setup_blueos_wsl.sh` (in una distro che c'era già `sudo` chiede la password) e riavvia la distro quando lo script lo chiede.
5. **Le porte di Windows:** controlla 80 e 8000 per BlueOS, e quelle di Isaac. Se una è occupata ti dice da chi, senza chiudere niente.
6. **I modelli 3-D:** il ROV e gli oggetti COCO. La prima volta servono rete e qualche minuto.
7. **Cockpit:** apre l'app desktop se la trova (in `%LOCALAPPDATA%\Programs\Cockpit`, o nel percorso di `UW_COCKPIT`), altrimenti BlueOS nel browser.
8. **`run_pool.bat`** con le opzioni che restano: stack su, SITL nuovo, BlueOS e DVL configurati in background, Isaac.

- **`pool.bat --check`** dice cosa manca senza cambiare niente.
- **`--no-props`** salta i modelli degli oggetti (al loro posto restano dei box).
- **`--no-cockpit`** non apre Cockpit.
- In Cockpit l'indirizzo del veicolo va impostato una volta sola: `127.0.0.1` (*Settings → General*).

### Windows 10 e 11

WSL ha due tipi di rete, e `pool.bat` e `hil.bat` si adattano da soli:

| | Windows 11 22H2 e successivi | Windows 10 (e Windows 11 21H2) |
|---|---|---|
| rete di WSL | *mirrored*: `127.0.0.1` è lo stesso per Windows e WSL | *NAT*: WSL sta dietro Windows, a un indirizzo che può cambiare a ogni riavvio |
| la fisica, l'A50 e il canale di controllo ascoltano su | 127.0.0.1 | l'indirizzo di Windows nella rete di WSL, letto a ogni avvio |
| firewall | niente | due regole, `uw-pool-wsl-udp` e `uw-pool-wsl-tcp`: Windows chiede il permesso una volta |
| BlueOS, DVL e video da Windows | `localhost` | `localhost` (lo inoltra WSL) |
| componenti di Windows da attivare | uno | due |

- Su Windows 10 si parte da **`pool.bat`**, non da `run_pool.bat`: è `pool.bat` che aggiunge gli indirizzi.
- Se WSL sceglie per sé una rete che contiene quella dei container (172.31.250.0/24), `pool.bat` si ferma e lo dice: riavvia Windows.
- **Il video in Cockpit:** passa in UDP (WebRTC), che `localhost` non inoltra, e arriva direttamente dall'indirizzo di WSL. La prima volta Windows chiede se sbloccare Cockpit nel firewall: *Allow*. Provato con questa rete su Windows 11 (2026-12-07), non ancora su un Windows 10.
- **Isaac Sim 5.1 va su entrambi.** La 6.1 non supporta più Windows 10.
- La stessa strada si prova su Windows 11 con `networkingMode=nat` in `.wslconfig`.

### Cosa è provato

In una VM Windows 11 su linus (§7), il 2026-12-07 e 08: l'installazione da zero, anche da GitHub con i permessi di Windows veri, e `pool.bat --test` 18/18. Cockpit riceve telemetria e video (un'immagine di prova) sia con la rete condivisa sia con `networkingMode=nat`, quella di Windows 10. L'HIL con la Pi finta passa `fly` 13/13 e `smoke` 11/11.

In una VM Windows 10 22H2 (build 19045.2965, inglese) su linus, il 2026-12-10: l'installazione da zero da GitHub con i comandi PowerShell del README, riavvio compreso (36 minuti), `pool.bat --test` 18/18 sulla rete NAT, e l'HIL con la Pi finta: `hil.bat setup`, `fly` 13/13, `smoke` 11/11. La prova ha trovato un errore solo di Windows 10: `Get-NetFirewallRule` senza diritti di amministratore dà "accesso negato", quindi le regole del firewall sembravano sempre mancanti. `pool.bat` chiedeva il permesso a ogni avvio e `hil.bat` non partiva. Ora le regole si leggono nel registro. In questa VM le richieste di permesso di Windows passano da sole (§7), quindi qui non sono provate.

**Non ancora provati:** un PC fisico con Windows 10, Isaac su Windows con questo installer, l'HIL con la Pi vera. I §2–§5 restano la strada a mano e la guida ai problemi, e le note vanno in `output/pool/work_notes.md` (§6).

## 1. Come è messo

```
 Windows                                              WSL2: distro Ubuntu-24.04, Docker Engine, rete "mirrored"
 run_pool.bat ─► python -m uw pool (Isaac, nativo)    stack.sh up ─► docker compose --profile work
   fisica   UDP 127.0.0.1:9002  ◄──── lockstep ────►    sitl (ArduSub 4.5.7) ── MAVLink UDP 14551 ──► blueos (:80)
   A50      TCP 127.0.0.1:16171, HTTP :8061 ◄───────    dvl-host (estensione DVL, :9001)
                                                          └─ host.docker.internal = dvl-gateway-host (bridge .3)
                                                               └─► mavlink2rest di BlueOS ──► VISION_POSITION_DELTA
   ffmpeg   RTSP ─────────────────────────────────►     mediamtx :8654 ◄── pull ── camera manager di BlueOS
 Cockpit (app desktop o estensione) + gamepad ─────►    BlueOS su http://localhost
```

- Con la rete mirrored di WSL, il `127.0.0.1` di WSL è quello di Windows (su Windows 10 cambia: §0, "Windows 10 e 11"). Tra i due lati passano solo connessioni su loopback:
  - la fisica (UDP 9002);
  - il DVL (TCP 16171 e 8061);
  - il video (RTSP 8654);
  - browser e Cockpit verso BlueOS.
- BlueOS e l'estensione DVL girano in rete host dentro WSL. Il gateway dell'estensione sta su una rete bridge docker (172.31.250.0/24), dove vede WSL come 172.31.250.1.
- Su linus la stessa catena è provata: `pool_smoke.py --dvl` passa 18/18 con l'estensione in rete host, il 2026-11-26. **Sulla Work niente è ancora provato:** i punti a rischio sono in §5.

## 2. Preparazione (una volta)

**Requisiti:**
- Windows 11, oppure Windows 10 21H2 o 22H2 aggiornato (§0, "Windows 10 e 11"), e `wsl --version` ≥ 2.0.
- L'ambiente Isaac nativo della room9: `F:\envs\isaac`, con `python deploy\hil\windows\setup_native.py --write` già fatto (`deploy/hil/windows/README.md`).

1. **Repo aggiornato.** `git pull` su `main`, con `git status` pulito.
2. **Fine riga.** Lo stack in WSL legge script e parametri da questa stessa copia del repo, attraverso `/mnt/<disco>/...`. Se Git per Windows li ha scritti con fine riga CRLF, l'immagine di SITL e gli script bash si rompono.
   - `.gitattributes` li fissa a LF, ma una copia fatta prima può averli ancora sbagliati.
   - Controllo: `git ls-files --eol docker deploy/hil/windows/pool | findstr "w/crlf" | findstr "eol=lf"` non deve stampare nulla.
   - Se stampa qualcosa, e solo con `git status` pulito: `git rm -rq --cached .` e poi `git reset -q --hard`.
3. **La rete di WSL.**
   - Se `%UserProfile%\.wslconfig` non esiste, copiaci `deploy\hil\windows\pool\wslconfig.example` (su Windows 10 `wslconfig.win10.example`).
   - Se esiste, aggiungi le chiavi dell'esempio senza togliere le altre: valgono per tutte le distro.
   - Poi `wsl --shutdown`.
4. **La distro.** `wsl -l -v`; se manca, `wsl --install -d Ubuntu-24.04`.
   - Con un altro nome, imposta `UW_WSL_DISTRO=<nome>` prima di `run_pool.bat`.
   - Se c'è Docker Desktop con l'integrazione WSL attiva su questa distro, disattiva l'integrazione per lei: BlueOS vuole Docker Engine dentro la distro, con la vera rete host.
5. **Dentro la distro**, dalla cartella del repo (es. `cd /mnt/f/<percorso>/underwater_ws`): `bash deploy/hil/windows/pool/setup_blueos_wsl.sh`.
   - La prima volta abilita systemd e chiede `wsl --shutdown`: rilancialo dopo.
   - Poi installa Docker e i pacchetti Python, e aggiunge l'utente al gruppo docker: chiudi e riapri la distro.
   - Alla fine stampa gli avvisi da leggere: rete non mirrored, porte già prese su Windows, fine riga CRLF.
6. **Lo stack:** `bash deploy/hil/windows/pool/stack.sh up`.
   - La prima volta costruisce l'immagine di SITL (circa 3 minuti) e scarica BlueOS, l'estensione, nginx e mediamtx (circa 2 GB).
   - Con BlueOS partito (1–2 minuti), `bash deploy/hil/windows/pool/stack.sh status` deve dare `[ok]` su BlueOS e sul gateway DVL. Heartbeat, A50 e camera restano `FAIL` finché Isaac non gira: è normale.
7. **Il modello 3D del ROV**, su Windows, nella shell di `uw.bat`: `python -m uw py vehicles/bluerov2_heavy/fetch_bluerov2.py`. Scrive `vehicles\bluerov2_heavy\assets\bluerov2_heavy.usd`; senza, la vasca mostra un parallelepipedo.
8. **Cockpit**, a scelta:
   - **App desktop per Windows**, dalle release di github.com/bluerobotics/cockpit, versione 1.19.0 come su linus. Si collega con *Settings → General → Global vehicle address* = `127.0.0.1`.
   - **Estensione di BlueOS:** `http://localhost` → *Extensions* → *Cockpit* → *Install*. Poi si apre dal menu di BlueOS.

   Il gamepad va collegato a Windows (USB o Bluetooth).

## 3. Ogni sessione

```bat
deploy\hil\windows\pool\run_pool.bat --gui
```

Altre opzioni:
- `--preset turbid` o `--preset murky`: acqua torbida;
- `--view chase`: stream con la camera alle spalle del ROV;
- senza `--gui`: headless.

`run_pool.bat`, in ordine:
1. porta su lo stack in WSL (`stack.sh up`; se è già su non fa nulla);
2. riavvia SITL, perché una fisica nuova vuole un EKF nuovo (docs/pool.md, "Riavvia SITL insieme alla fisica");
3. apre una finestra ridotta a icona che aspetta il veicolo e poi configura BlueOS e il DVL (`stack.sh configure`, log in `output\pool\blueos_setup.log`);
4. lancia Isaac, con il log in `output\pool\run.log`.

Cosa aspettarsi:
- **Isaac** è pronto in 1–3 minuti. La prima volta compila gli shader per diversi minuti a 0 fps (su linus circa 3).
- **`run.log`:** ogni 10 s una riga di statistiche: fps, pacchetti fisici/s (400), stalli (0), report del DVL.
- **`blueos_setup.log`:** finisce con `done.`
- **Poi:** Cockpit, arm, e si vola.

**Stop:** `Ctrl+C` nella finestra di `run_pool.bat`. Lo stack in WSL può restare su; per spegnerlo, `wsl -d Ubuntu-24.04 -- bash deploy/hil/windows/pool/stack.sh down` dalla cartella del repo.

## 4. Verifica (la prima volta, in ordine)

Al primo errore fermati e vai a §5.

| # | Cosa | Come | Atteso |
|---|---|---|---|
| 1 | rete WSL | `wslinfo --networking-mode` (in WSL) | `mirrored`; `nat` su Windows 10 |
| 2 | stack completo, con Isaac su | `bash deploy/hil/windows/pool/stack.sh status` | tutte le righe `[ok]` |
| 3 | fisica ↔ SITL | statistiche in `output\pool\run.log`; `stack.sh logs sitl` | 400 pacchetti/s, 0 stalli; SITL non ripete "No JSON sensor message" |
| 4 | video | browser su Windows: `http://localhost:8889/rov` | la camera di bordo con l'acqua |
| 5 | BlueOS | `http://localhost` | veicolo collegato; in *Video* lo stream "Isaac ROV camera" running |
| 6 | DVL | `http://localhost:9001` | stato "Running", la traccia sulla mappa |
| 7 | prova di volo automatica | in WSL, nessuno che pilota: `bash deploy/hil/windows/pool/stack.sh smoke --dvl` (circa 4 minuti) | `18/18 checks passed` |
| 8 | pilota | Cockpit + gamepad | video; arm, discesa, DEPTH HOLD, POSHOLD, luci, tilt |
| 9 | prestazioni | `output\pool\run_stats.json`, `nvidia-smi` | 30 fps; annota VRAM e ms di render |

## 5. Se qualcosa non va

I punti dove la Work può differire da linus, dal più probabile.

**Regolazioni locali senza toccare file in git:**
- Lo stack legge `deploy/docker/pool/.env`, che è in `.gitignore`: variabili come `PHYSICS_HOST=...` e `DVL_HOST=...`, una per riga.
- Isaac prende `--set chiave=valore` in coda a `run_pool.bat`.

| Sintomo | Causa probabile | Cosa fare |
|---|---|---|
| BlueOS non parte; `stack.sh logs blueos` dice "address already in use" | porta 80 o 8000 presa su Windows | `netstat -ano \| findstr :80` e `tasklist /fi "pid eq <PID>"`. Con IIS: `net stop w3svc` (da amministratore). Con PID 4 (http.sys): `netsh http show servicestate`. **Non disinstallare né disattivare nulla in modo permanente senza chiedere all'utente.** |
| `run.log`: 0 pacchetti fisici/s; SITL aspetta la fisica | l'UDP sul loopback mirrored non passa | In `deploy/docker/pool/.env`: `PHYSICS_HOST=<IPv4 di Windows>`. Poi `run_pool.bat --set physics.bind=0.0.0.0`. Windows può chiedere il permesso del firewall per python.exe: consentilo sulle reti private. |
| `status`: "A50 emulated" FAIL con Isaac su | il TCP verso Windows non passa sul loopback | In `deploy/docker/pool/.env`: `DVL_HOST=<IPv4 di Windows>:8061`. Poi `--set dvl.device.bind=0.0.0.0`. |
| `status`: "DVL gateway" FAIL; l'estensione resta su "waiting for cable-guy" | la rete bridge docker non funziona con la rete mirrored | Annota `ip addr` e `docker network inspect uw-pool-blueos` e riporta a linus: serve un'altra strada. |
| `status`: "camera publishing" FAIL con Isaac su | ffmpeg non raggiunge mediamtx | In `run.log` cerca l'errore di `stream`. Prova `--set stream.url=rtsp://<IPv4 di Windows>:8654/rov`. |
| Cockpit: "All available video stream IPs are being blocked" | Cockpit ricorda l'indirizzo da cui arrivava il video, e quello di WSL può cambiare a ogni riavvio (Windows 10) | *Close*. Se il video non torna: Settings > Video, svuota "Allowed WebRTC remote IP Addresses". |
| Video ok in `:8889` ma non in Cockpit | WebRTC (UDP) tra Windows e WSL | `hostAddressLoopback=true` in `.wslconfig` (c'è nell'esempio), poi `wsl --shutdown`. Prova anche l'altra variante di Cockpit (§2.8). |
| `blueos_setup.log`: "no live heartbeat" | SITL non manda a BlueOS, o la fisica non gira | `stack.sh logs sitl`: SITL manda a `udpclient:127.0.0.1:14551`; BlueOS ascolta su 14551 (board Manual). Rilancia `stack.sh configure`. |
| Il ROV si disarma dopo 3 s in Cockpit | il failsafe `FS_PILOT_INPUT` | In Cockpit attiva l'invio del joystick anche con la finestra senza focus. |
| Al primo avvio in assoluto ArduSub rifiuta POSHOLD | il suo EKF non ha ancora una posizione: circa 45 s con una memoria vuota, 6 s dalla seconda volta | Aspetta e riprova. `smoke --dvl` aspetta da solo. |
| Su Windows 10 `status` dà "A50 emulated" FAIL, o SITL aspetta la fisica | il firewall, o `run_pool.bat` lanciato da solo | `pool.bat --check`, poi `pool.bat`. |
| POSHOLD deriva, prua sbagliata in ArduSub | SITL non riavviato insieme alla fisica | `run_pool.bat` lo fa sempre. Se lanci `uw pool` a mano, prima `stack.sh restart-sitl`. |
| `stack.sh` o l'entrypoint di SITL: `$'\r': command not found` | file con fine riga CRLF | §2.2, poi `docker compose -f deploy/docker/pool/compose.yaml build --no-cache sitl` |

## 6. Cosa riportare a linus

In `output/pool/work_notes.md`:
- **data e versioni:** build di Windows (`winver`), `wsl --version`, driver NVIDIA (`nvidia-smi`);
- **verifiche:** l'esito di ogni riga di §4 con i numeri: fps, VRAM, ms di render, risultato di `smoke --dvl`;
- **regolazioni:** il contenuto esatto di `deploy/docker/pool/.env` e i `--set` usati;
- **modifiche:** `git diff` delle modifiche locali, con il motivo di ciascuna;
- **errori:** per ogni errore, le righe rilevanti di `run.log`, `blueos_setup.log` e `stack.sh logs <servizio>`.

## 7. La VM di prova (linus)

Due VM usa e getta su linus, Windows 11 (`uw-win11`) e Windows 10 (`uw-win10`, con `UW_WIN=10` davanti a ogni comando), per provare l'installazione da zero e tutto quello che non chiede la GPU. Isaac resta da provare sulla Work.

**Una volta:** la virtualizzazione attiva nel BIOS di linus (*Advanced → CPU Configuration → Intel Virtualization Technology*; senza non c'è `/dev/kvm`), e le ISO:
- Windows 11: quella di valutazione di [Windows 11 Enterprise](https://www.microsoft.com/en-us/evalcenter/download-windows-11-enterprise) (90 giorni), in `/HDD2T/vm/win11-ent-eval-x64-en-us.iso`.
- Windows 10: la [ISO 22H2 a 64 bit](https://www.microsoft.com/software-download/windows10ISO), in qualsiasi lingua, in `/HDD2T/vm/win10-22h2-x64.iso`. La pagina la offre solo a un browser che non è su Windows. Installa la Pro senza attivarla.

```bash
W=deploy/hil/windows/vm/winvm.sh
bash $W create            # Windows senza domande (il disco di /HDD2T è meccanico: può volerci più di un'ora)
bash $W snapshot pulito   # per rifare l'installazione da zero: winvm.sh revert pulito
bash $W install           # il commit corrente del branch, come su un PC nuovo, riavvio compreso
bash $W test              # pool.bat --test; il rapporto torna in output/winvm/<vm>/
bash $W cable             # il cavo della Pi alla VM, poi nella sua finestra: hil.bat setup, hil.bat, hil.bat fly
bash $W fakepi            # al posto di `cable`, senza la Pi: quella finta in un container, stampa la sua password SSH
```

Se `create` scade prima che Windows sia pronto, la VM resta accesa: `winvm.sh view` mostra lo schermo e `winvm.sh wait` riprende l'attesa.

Dopo `install` conviene un secondo snapshot (`winvm.sh snapshot installato`, diversi minuti su /HDD2T), per rifare solo le prove. Nella VM WSL apre da sé una finestra di benvenuto: si chiude e basta.

Senza GPU la VM si satura appena Cockpit mostra un video a 720p: le prove di prestazioni qui non valgono.

Solo i commit arrivano nella VM: le modifiche non committate no. La VM non chiede conferme (UAC automatico) ed entra da sola: non è un esempio da copiare su un PC vero.
