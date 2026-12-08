<p align="center"><img src="/docs/windows/img/banner.jpg" alt="underwater_ws: un BlueROV2 Heavy simulato nella vasca prove" width="100%"></p>

<p align="center">
  <img src="https://img.shields.io/badge/Windows-11_%7C_10-0078D4?style=flat-square" alt="Windows 11 e 10">
  <img src="https://img.shields.io/badge/ArduSub-4.5.7-444?style=flat-square" alt="ArduSub 4.5.7">
  <img src="https://img.shields.io/badge/BlueOS-1.5.0--beta.43-444?style=flat-square" alt="BlueOS 1.5.0-beta.43">
  <img src="https://img.shields.io/badge/Isaac_Sim-5.1-76B900?style=flat-square" alt="Isaac Sim 5.1">
  <a href="/LICENSE"><img src="https://img.shields.io/badge/licenza-Apache_2.0-444?style=flat-square" alt="Licenza Apache 2.0"></a>
</p>

# Simulatore di BlueROV2 Heavy

Simulatore software-in-the-loop e hardware-in-the-loop di un BlueROV2 Heavy, per ricerca su controllo, navigazione e percezione subacquea.

- **Simulati:** la dinamica a 6 gradi di libertà (modello di Fossen), gli 8 propulsori, la corrente, il DVL Water Linked A50 e la camera di bordo con la torbidità dell'acqua (Isaac Sim).
- **Reali:** ArduSub, BlueOS, l'estensione DVL e Cockpit, gli stessi programmi usati sul veicolo.

> [!IMPORTANT]
> **Per usare il simulatore serve Isaac Sim, quindi una GPU NVIDIA RTX.** Senza Isaac Sim non c'è la camera: non si vede la vasca e non si può pilotare. L'installazione senza Isaac Sim ha senso solo per verifiche automatiche, prove dell'autopilota e hardware-in-the-loop.

| Con Isaac Sim | Senza Isaac Sim |
|---|---|
| <img src="/docs/windows/img/camera.jpg" alt="Camera di bordo simulata da Isaac Sim"> | <img src="/docs/windows/img/cockpit_strumenti.png" alt="Cockpit senza video: solo gli strumenti"> |
| Camera di bordo, trasmessa in Cockpit. Immagine calcolata su Linux con lo stesso codice. | Cockpit su Windows: solo prua, assetto e telemetria, nessuna immagine. |

| | |
|---|---|
| [1. Requisiti](#1-requisiti) | [5. Uso](#5-uso) |
| [2. Installazione](#2-installazione) | [6. Scenari e disturbi](#6-scenari-e-disturbi) |
| [3. Benchmark del PC](#3-benchmark-del-pc) | [7. Hardware-in-the-loop](#7-hardware-in-the-loop) |
| [4. Verifica](#4-verifica) | [8. Problemi noti](#8-problemi-noti) |

## 1. Requisiti

| | Richiesto | Come controllare |
|---|---|---|
| Sistema | Windows 11, oppure Windows 10 build 19044.2311 / 19045.2311 o successiva | `winver` |
| Virtualizzazione | attiva nel BIOS (Intel VT-x o AMD SVM) | Gestione attività, *Prestazioni*, *CPU* |
| GPU | **NVIDIA RTX con almeno 8 GB** | `nvidia-smi` |
| Spazio su disco | 45 GB, di cui 30 per Isaac Sim | |
| Utente | con diritti di amministratore | |

Senza Isaac Sim bastano 15 GB e qualsiasi GPU, con i limiti indicati sopra.

## 2. Installazione

Apri **Terminale** (su Windows 10: **PowerShell**), non come amministratore, e incolla:

```powershell
curl.exe -LO https://raw.githubusercontent.com/sjckness/underwater_ws/windows11/install.bat
.\install.bat -Isaac
```

Per l'installazione senza Isaac Sim, togli `-Isaac`. Si può aggiungere in seguito, con lo stesso comando dalla cartella `~\underwater_ws`.

**Prima fase.** Installa Git, Python 3.11, Cockpit, Isaac Sim (il download più lungo) e WSL. Windows chiede il permesso tre volte: *Git for Windows*, *Dism Image Servicing Utility*, *Windows installer*. Rispondi sempre **Sì**.

<p align="center"><img src="/docs/windows/img/uac.png" alt="Richiesta di permesso di Windows per Git" width="38%"></p>

La fase finisce con la riga gialla `RESTART the PC now`:

<p align="center"><img src="/docs/windows/img/install_1.png" alt="Fine della prima fase dell'installazione" width="88%"></p>

**Riavvio.** Riavvia il PC. Dopo il login l'installazione riprende da sola, anche con un paio di minuti di ritardo.

**Seconda fase.** Prepara Ubuntu in WSL, installa Docker, compila ArduSub, scarica BlueOS e alla fine misura il PC ([sezione 3](#3-benchmark-del-pc)). Se WSL apre una finestra di benvenuto, chiudila.

<p align="center"><img src="/docs/windows/img/install_2.png" alt="Seconda fase: compilazione di ArduSub" width="88%"></p>

L'installazione è completa quando compare:

```text
[install] done. Double click "Vasca prove" (pool.bat) to fly; `pool.bat --test` checks everything by itself.
```

Il simulatore è in `C:\Users\<utente>\underwater_ws`. Sul desktop ci sono tre icone: *Vasca prove*, *HIL Raspberry*, *Benchmark PC*. Se qualcosa si interrompe, rilancia `install.bat`: riprende dal punto in cui era.

## 3. Benchmark del PC

```powershell
cd ~\underwater_ws
.\bench.bat
```

Dura circa 3 minuti e gira anche alla fine dell'installazione. Misura il simulatore vero, con ArduSub, BlueOS e il DVL in funzione:

- **real time:** la velocità rispetto al tempo reale (1.000x), i due secondi peggiori e gli stalli, cioè i ritardi oltre 0,1 s;
- **reserve:** la velocità massima, senza il vincolo del tempo reale;
- **Isaac:** i fotogrammi al secondo della camera, se Isaac Sim è installato.

Il risultato è il livello peggiore tra le misure:

| Risultato | Tempo reale | 2 s peggiori | Stalli al minuto | Riserva | Camera (30 fps) | Significato |
|---|---|---|---|---|---|---|
| `EXCELLENT` | ≥ 0,995x | ≥ 0,98x | 0 | ≥ 3x | ≥ 29,4 fps | tempo reale con ampio margine |
| `GOOD` | ≥ 0,99x | ≥ 0,95x | ≤ 1 | ≥ 1,5x | ≥ 28,5 fps | tempo reale senza rallentamenti |
| `AT THE LIMIT` | ≥ 0,97x | ≥ 0,80x | ≤ 6 | ≥ 1,15x | ≥ 24 fps | **minimo richiesto**: chiudi gli altri programmi |
| `TOO SLOW` | | | | | | sotto il minimo: la simulazione rallenta |

<p align="center"><img src="/docs/windows/img/bench.png" alt="Risultato del benchmark in una macchina virtuale" width="88%"></p>
<p align="center"><sub>Esempio in una macchina virtuale con 4 core di un i7-9700K: <code>TOO SLOW</code>. La verifica della sezione 4 passa comunque 18/18, ma il pilotaggio non è fluido.</sub></p>

Per confronto, lo stesso processore senza virtualizzazione, su Linux e senza BlueOS: tempo reale 1,000x, nessuno stallo, riserva 4,2x.

Le soglie sono una nostra scelta e verranno riviste con le misure su più PC.

## 4. Verifica

```powershell
cd ~\underwater_ws
.\pool.bat --test
```

Avvia il sistema, configura BlueOS e il DVL ed esegue un volo automatico di circa 3 minuti: armamento, discesa, mantenimento di quota e posizione, traslazioni, rotazione, risalita, disarmo. Il risultato atteso è `18/18 checks passed` seguito da `PASSED`:

<p align="center"><img src="/docs/windows/img/test.png" alt="Volo automatico: 18 controlli su 18 superati" width="88%"></p>

```text
[pool] PASSED: logs in C:\Users\...\underwater_ws\output\pool\test
```

La riga `[FAIL] camera publishing` nella parte `status` è attesa, perché questa prova gira sempre senza Isaac Sim. Non controlla quindi la camera: quella si verifica avviando il simulatore e aprendo <http://localhost:8889/rov>. I registri sono in `output\pool\test`.

## 5. Uso

**Avvio.** Doppio clic su *Vasca prove*, oppure:

```powershell
cd ~\underwater_ws
.\pool.bat
```

Si aprono la finestra del simulatore e Cockpit. La finestra del simulatore deve restare aperta. Al primo avvio Isaac Sim compila gli shader per alcuni minuti, e l'immagine arriva solo dopo. Ogni 10 secondi il registro `output\pool\run.log` riporta lo stato. I valori di riferimento sono 30 fps, 400 packets/s e 0 stalls:

```text
30.0 fps (render 7.1, water 1.6, loop 9.6 ms); physics 400 packets/s, sim t 60.0 s, 0 stalls; ...
```

Per vedere anche la scena dall'esterno, in una finestra 3D:

```powershell
.\pool.bat --gui
```

**Cockpit.** Al primo avvio:

1. chiudi le due finestre di benvenuto con *Don't show again*;
2. apri il menu a sinistra, *Settings*, *General*;
3. in *Vehicle network connection (global address)* scrivi `127.0.0.1` e premi **Apply**. Sotto *MAVLink2REST URI* deve comparire `Status: connected`;
4. se il firewall di Windows chiede di Cockpit, premi **Consenti**: serve al video.

<p align="center"><img src="/docs/windows/img/cockpit_indirizzo.png" alt="Cockpit collegato al veicolo simulato: Status connected" width="88%"></p>

**Modalità di volo.**

| Modalità | Comportamento |
|---|---|
| `MANUAL` | comandi diretti ai propulsori |
| `STABILIZE` | mantiene assetto e prua |
| `ALT_HOLD` | mantiene anche la profondità |
| `POSHOLD` | mantiene anche la posizione orizzontale, con il DVL |

**Pagine web**, con il simulatore in funzione:

| Indirizzo | Contenuto |
|---|---|
| <http://localhost> | BlueOS |
| <http://localhost:9001> | estensione DVL |
| <http://localhost:8889/rov> | camera di bordo |

**Arresto.** <kbd>Ctrl</kbd> + <kbd>C</kbd> nella finestra del simulatore.

## 6. Scenari e disturbi

Si scelgono all'avvio e si combinano tra loro:

```powershell
.\pool.bat --preset strong --preset turbid
```

| Opzione | Scenario |
|---|---|
| `--preset light` | corrente uniforme, 0,10 m/s |
| `--preset strong` | corrente uniforme, 0,40 m/s |
| `--preset gusty` | corrente a raffiche, 0,25 ± 0,08 m/s |
| `--preset pool10` | vasca 10 × 10 m invece di 50 × 25 m |
| `--preset gate30` | mare aperto, 30 m di profondità, paratoia sommersa con corrente propria |
| `--preset turbid` | acqua torbida, visibilità circa 5,8 m |
| `--preset murky` | acqua molto torbida, visibilità circa 2,5 m |
| `--gui` | finestra 3D di Isaac Sim |
| `--view chase` | camera esterna dietro il veicolo |

<p align="center"><img src="/docs/windows/img/acqua.jpg" alt="Acqua limpida, turbid e murky" width="100%"></p>
<p align="center"><sub>Da sinistra: acqua limpida, <code>turbid</code>, <code>murky</code>. Immagini di Isaac Sim, calcolate su Linux con lo stesso codice.</sub></p>

**Durante la simulazione**, da un secondo terminale in `~\underwater_ws`.

Corrente di 0,3 m/s a 90°, raggiunta in 3 s:

```powershell
.\sim.bat current --speed 0.3 --dir 90 --ramp 3
```

Acqua di nuovo ferma:

```powershell
.\sim.bat still --ramp 2
```

Posizione e velocità vere del veicolo, 5 volte al secondo:

```powershell
.\sim.bat stream --rate 5
```

Modelli, parametri e misure: [docs/pool.md](/docs/pool.md).

## 7. Hardware-in-the-loop

ArduSub gira su una Raspberry Pi 5 con BlueOS, collegata al PC con un cavo di rete. Il PC calcola la fisica. La preparazione della Pi è in [docs/HIL_PI.md](/docs/HIL_PI.md).

Configurazione di rete, firewall e chiave SSH, una volta sola:

```powershell
.\hil.bat setup
```

Avvio, oppure icona *HIL Raspberry*:

```powershell
.\hil.bat
```

Controllo della Pi, da un secondo terminale. Atteso: `11/11 passed`.

```powershell
.\hil.bat smoke
```

Volo automatico, da un secondo terminale. Atteso: `13/13 checks passed`.

```powershell
.\hil.bat fly
```

> [!WARNING]
> `hil.bat fly` arma l'autopilota. Usalo solo con una Pi da banco, mai con una Pi collegata a propulsori reali.

## 8. Problemi noti

Il primo controllo da fare elenca ciò che manca, senza modificare nulla:

```powershell
cd ~\underwater_ws
.\pool.bat --check
```

**Installazione**

| Sintomo | Causa | Soluzione |
|---|---|---|
| `STOP  virtualization is off` | virtualizzazione disattivata | attiva Intel VT-x o AMD SVM nel BIOS, poi rilancia `install.bat` |
| `STOP  Windows 10 build ...` | mancano aggiornamenti | esegui Windows Update, poi rilancia |
| `STOP` dopo una richiesta di permesso | risposta No, o richiesta scaduta | rilancia e rispondi Sì |
| `the download of ... is not the expected file` | download interrotto o modificato da un proxy | rilancia; se si ripete, cambia rete |
| dopo il riavvio non riparte | avvio ritardato dei programmi al login | attendi 3 minuti, poi lancia `install.bat` in `~\underwater_ws` |
| «PC protetto da Windows» | file scaricato dal browser e non firmato | *Ulteriori informazioni*, *Esegui comunque* |

Registro completo: `%LOCALAPPDATA%\uw\install.log`.

**Avvio**

| Sintomo | Causa | Soluzione |
|---|---|---|
| porta 80 o 8000 occupata | un altro server web, spesso IIS | `pool.bat` indica il programma: chiudilo e rilancia |
| `WSL picked the network ...` | WSL usa la stessa rete dei container | riavvia Windows |
| `nessun ambiente Isaac ... parto senza Isaac` | Isaac Sim non è installato: mancherà la camera | `install.bat -Isaac` |

**Uso**

| Sintomo | Causa | Soluzione |
|---|---|---|
| Cockpit non si collega | indirizzo del veicolo errato | *Settings*, *General*, *Vehicle network connection*: `127.0.0.1`, poi *Apply* |
| il veicolo si disarma dopo 3 s | Cockpit non invia il joystick quando perde il focus | abilita in Cockpit l'invio del joystick senza focus |
| `POSHOLD` rifiutato al primo avvio | l'EKF non ha ancora una posizione | attendi un minuto e riprova |
| nessuna immagine in Cockpit | Isaac Sim non installato, o primo avvio in corso | installa con `install.bat -Isaac`; al primo avvio attendi la compilazione degli shader |
| `All available video stream IPs are being blocked` | Cockpit ha memorizzato un indirizzo non più valido | *Close*; se persiste, *Settings → Video*, svuota *Allowed WebRTC remote IP Addresses* |
| simulazione rallentata | PC sotto il minimo, o alimentato a batteria | `bench.bat`; chiudi gli altri programmi, collega l'alimentatore |

Per altri problemi apri una [issue](https://github.com/sjckness/underwater_ws/issues) e allega `install.log` e `output\pool\test`. I file contengono il nome utente e i percorsi del PC: controllali prima di pubblicarli.

## 9. Architettura

```mermaid
flowchart LR
    subgraph W["Windows"]
        P["Fisica del veicolo<br/>400 Hz"]
        I["Isaac Sim<br/>scena e camera"]
        C["Cockpit"]
    end
    subgraph L["WSL2, Docker"]
        S["ArduSub SITL"]
        D["Estensione DVL"]
        B["BlueOS"]
        M["mediamtx"]
    end
    P -->|"posa"| I
    P <-->|"PWM, sensori"| S
    P -->|"A50 emulato"| D
    S <-->|MAVLink| B
    D -->|"velocità"| B
    I -->|RTSP| M
    M -->|video| B
    B <-->|"MAVLink, WebRTC"| C
```

| File | Funzione |
|---|---|
| `install.bat` | installazione e ripresa dopo un'interruzione |
| `bench.bat` | benchmark del PC |
| `pool.bat` | simulatore; `--test` verifica, `--check` diagnosi |
| `sim.bat` | comandi al simulatore in funzione |
| `hil.bat` | hardware-in-the-loop con la Raspberry Pi |

Installazione manuale e dettagli di rete: [deploy/hil/windows/pool/README.md](/deploy/hil/windows/pool/README.md). Sonar, dataset, ROS 2 e veicolo reale: [README generale](/README.md).

## 10. Aggiornamento e rimozione

Aggiornamento:

```powershell
cd ~\underwater_ws
git pull
.\install.bat
```

Rimozione:

1. `wsl --unregister Ubuntu-24.04`. Elimina l'intera distribuzione, compresi eventuali altri dati al suo interno.
2. Elimina le cartelle `%USERPROFILE%\underwater_ws` e `%LOCALAPPDATA%\uw` e le icone sul desktop.
3. Disinstalla Cockpit, Git e Python 3.11 da *Impostazioni → App*, se non servono ad altro.

## 11. Stato delle prove

| Configurazione | Stato |
|---|---|
| Windows 11, installazione da zero da GitHub, verifica 18/18 | provata in macchina virtuale, dicembre 2026 |
| Cockpit, telemetria e video (immagine di prova) | provato nella stessa macchina |
| HIL con Raspberry Pi simulata: `fly` 13/13, `smoke` 11/11 | provato nella stessa macchina |
| Windows 10 | da provare; provata solo la sua configurazione di rete (NAT) su Windows 11 |
| **Isaac Sim installato su Windows con `install.bat -Isaac`** | **da provare**; lo stesso codice su Linux raggiunge 30 fps con una RTX 3080 |
| HIL da Windows con Raspberry Pi reale | da provare |

## 12. Licenza e crediti

Codice: [Apache License 2.0](/LICENSE). I componenti scaricati dall'installer mantengono la propria licenza: [ArduPilot](https://github.com/ArduPilot/ardupilot) (GPL-3.0), [BlueOS](https://github.com/bluerobotics/BlueOS) e [Cockpit](https://github.com/bluerobotics/cockpit) (AGPL-3.0 o commerciale), [mediamtx](https://github.com/bluenviron/mediamtx) (MIT), NVIDIA Isaac Sim (licenza NVIDIA).

Modelli 3D nelle immagini, convertiti e riscalati: BlueROV2 da [BlueSim](https://github.com/bluerobotics/bluesim), Blue Robotics (GPL-2.0); [Soccer Ball](https://sketchfab.com/3d-models/46c91864ef384158b0078e20bdbfe3e9) e [Backpack](https://sketchfab.com/3d-models/5655596f9efe47deb09df57a79b44e04), typhomnt (CC-BY-4.0); [Bike](https://sketchfab.com/3d-models/f256203558c24ea09385a861b917c75a), krichwow (CC-BY-4.0); [Water Bottle](https://sketchfab.com/3d-models/c002e2aa017d49ae8e6dbd295cca3914), Microsoft (CC-BY-4.0); [Canoe](https://sketchfab.com/3d-models/b2e32f87f5cc4d728404a62d6000f9ae), BoatUS Foundation (CC-BY-4.0); [Deep Diver](https://sketchfab.com/3d-models/a429a832e99641c4ad1d0bdd74d70fde), Miguelangelo Rosario (CC-BY-4.0); [Week 15 - Luggage Bake V2](https://sketchfab.com/3d-models/cd4dba634164441f850f42933885ea71), KoteTheCat (CC-BY-4.0); [Plastic Monobloc Chair 01](https://polyhaven.com/a/plastic_monobloc_chair_01), Kuutti Siitonen (CC0).
