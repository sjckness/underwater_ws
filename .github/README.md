<p align="center"><img src="/docs/windows/img/banner.jpg" alt="Un BlueROV2 Heavy simulato nella vasca prove" width="100%"></p>

<p align="center">
  <img src="https://img.shields.io/badge/Windows_11-provato-0078D4?style=for-the-badge" alt="Windows 11: provato">
  <img src="https://img.shields.io/badge/Windows_10-supportato,_da_provare-5E5E5E?style=for-the-badge" alt="Windows 10: supportato, da provare">
  <img src="https://img.shields.io/badge/prova_automatica-18%2F18-2EA043?style=for-the-badge" alt="Prova automatica 18 su 18">
  <a href="/LICENSE"><img src="https://img.shields.io/badge/licenza-Apache_2.0-F28D1A?style=for-the-badge" alt="Licenza Apache 2.0"></a>
</p>

<p align="center">
  <a href="#-parti-in-3-mosse"><b>Parti in 3 mosse</b></a> ·
  <a href="#-installazione-passo-per-passo">Installazione</a> ·
  <a href="#-controlla-che-funzioni">Prova automatica</a> ·
  <a href="#-vola">Vola</a> ·
  <a href="#-cambia-il-mondo">Cambia il mondo</a> ·
  <a href="#-hil-con-la-raspberry-pi">HIL</a> ·
  <a href="#-bug-classici">Bug classici</a>
</p>

Un **BlueROV2 Heavy** in una vasca di 50 × 25 m, sul tuo PC. Lo scafo e l'acqua sono simulati. Il resto è il software che gira sul ROV vero: **ArduSub** come autopilota, **BlueOS** come sistema di bordo, **Cockpit** per pilotare, e un DVL che tiene la posizione. Quello che impari qui vale anche in acqua.

## 🚀 Parti in 3 mosse

**1.** Premi <kbd>Win</kbd> + <kbd>R</kbd>, incolla questa riga e dai Invio:

```bat
cmd /k "cd /d %TEMP% & curl -fsSLO https://raw.githubusercontent.com/sjckness/underwater_ws/windows11/install.bat && install.bat"
```

**2.** Quando lo chiede, riavvia il PC. Al login l'installazione riprende da sola.

**3.** Doppio clic su **Vasca prove** sul desktop. Si vola.

> [!TIP]
> Nella nostra macchina di prova l'installazione dura circa 40 minuti, quasi tutti di download e compilazione. Devi solo rispondere **Sì** quando Windows chiede un permesso.

## 📋 Cosa serve

| | Minimo | Come controllare |
|---|---|---|
| **Windows** | 11, oppure 10 versione 21H2 o 22H2 aggiornata (build 19044.2311 o 19045.2311 in su) | <kbd>Win</kbd> + <kbd>R</kbd>, `winver` |
| **Virtualizzazione** | attiva nel BIOS (*Intel VT-x* o *AMD SVM*) | Gestione attività → Prestazioni → CPU: «Virtualizzazione: abilitata» |
| **Permessi** | il tuo utente deve poter rispondere Sì alle richieste di amministratore | |
| **Rete** | circa 3 GB da scaricare | |
| **Scheda video** | nessuna in particolare. Solo per la **scena 3D con la camera** serve una NVIDIA RTX | `nvidia-smi` |
| **Gamepad** | facoltativo, USB o Bluetooth | |

Senza una RTX funziona tutto tranne le immagini: il ROV vola, ma la camera non c'è.

## 🛠 Installazione passo per passo

<details>
<summary><b>Preferisci scaricare il file invece di incollare la riga?</b></summary>
<br>

Apri [`install.bat`](/install.bat), premi **Download raw file** (la freccia in alto a destra) e fai doppio clic sul file. Se compare «PC protetto da Windows», scegli *Ulteriori informazioni* → *Esegui comunque*: il file non è firmato. Ogni programma che scarica ha una versione fissa e un'impronta SHA-256 controllata.
</details>

### Prima parte: i programmi

Installa Git, Python 3.11, Cockpit e WSL, e mette le icone sul desktop. Questo è quello che devi vedere:

<p align="center"><img src="/docs/windows/img/install_1.png" alt="La finestra di install.bat alla fine della prima parte: RESTART the PC now" width="85%"></p>

Le righe `ok` erano già a posto, le righe `...` sono state installate adesso.

<table>
<tr>
<td width="42%"><img src="/docs/windows/img/uac.png" alt="Windows chiede il permesso per Git"></td>
<td>

**Windows chiede il permesso tre volte:**

1. *Git for Windows*
2. *Dism Image Servicing Utility* (attiva WSL)
3. *Windows installer* (installa WSL)

Rispondi **Sì** a tutte. Il pulsante già selezionato è No, quindi attento all'Invio. Se ne perdi una, rilancia `install.bat`: riparte da dove era.

</td>
</tr>
</table>

### Il riavvio

Quando leggi la riga gialla `RESTART the PC now`, riavvia. Dopo il login aspetta: la finestra si riapre da sola, anche dopo un paio di minuti.

### Seconda parte: il software del ROV

Prepara Ubuntu dentro WSL, installa Docker, compila ArduSub e scarica BlueOS. È la parte più lunga:

<p align="center"><img src="/docs/windows/img/install_2.png" alt="La seconda parte dell'installazione mentre compila ArduSub" width="85%"></p>

WSL può aprire una sua finestra di benvenuto: chiudila e basta. È finita quando leggi:

```text
[install] done. Double click "Vasca prove" (pool.bat) to fly; `pool.bat --test` checks everything by itself.
```

### Con la scena 3D (NVIDIA RTX)

Da `%USERPROFILE%\underwater_ws`:

```bat
install.bat -Isaac
```

Aggiunge Isaac Sim 5.1, circa 30 GB. Si può fare anche dopo, sopra un'installazione già fatta.

## ✅ Controlla che funzioni

Apri il Prompt dei comandi:

```bat
cd %USERPROFILE%\underwater_ws
pool.bat --test
```

Accende tutto, configura BlueOS e il DVL, poi **fa volare il ROV da solo** per qualche minuto: si arma, scende, tiene la quota, tiene la posizione, trasla, gira, risale e si disarma. Alla fine devi leggere:

```text
  [ok] arm in MANUAL: armed
  [ok] dive: depth 0.12 -> 1.50 m
  [ok] ALT_HOLD holds depth: 1.0 cm peak to peak over 8 s, after 8 s to settle
  [ok] POSHOLD holds position: 4.5 cm at most from where it was, over 10 s
  ...
18/18 checks passed

[pool] test result
  [ok] up
  [ok] restart-sitl
  [ok] configure
  [ok] status
  [ok] smoke
  [ok] physics still running
[pool] PASSED: logs in C:\Users\...\underwater_ws\output\pool\test
```

I numeri cambiano un po' a ogni volo. Contano `18/18` e `PASSED`.

> [!NOTE]
> Più in alto compare `[FAIL] camera publishing`. È normale: la prova gira senza Isaac, quindi nessuno manda la camera, e non conta come errore.

## 🎮 Vola

**Doppio clic su *Vasca prove*** (oppure `pool.bat`). Si aprono una finestra nera con i numeri della simulazione e Cockpit. Lascia aperta la finestra nera: è il simulatore.

```text
link: 399 Hz, rtf 0.999, 2 resent, 0 missed, 0 SITL restarts, 0 stalls, step p50 0.741 ms
```

`rtf` è la velocità: **1.000 è il tempo reale**. Se resta sotto 0.95, il PC non ce la fa.

**Solo la prima volta**, di' a Cockpit dov'è il ROV: *Settings → General → Global vehicle address* = `127.0.0.1`. Se il firewall chiede di Cockpit, premi **Consenti**: serve al video.

**Poi:** collega il gamepad, arma, scendi.

| Modo | Cosa fa |
|---|---|
| `MANUAL` | comandi diretti, nessun aiuto |
| `STABILIZE` | tiene l'assetto e la prua |
| `ALT_HOLD` (*depth hold*) | tiene anche la profondità |
| `POSHOLD` | tiene anche la posizione, grazie al DVL: molla gli stick e sta fermo |

**Le altre pagine**, mentre il simulatore gira:

| Indirizzo | Cosa |
|---|---|
| <http://localhost> | BlueOS, come sul ROV vero |
| <http://localhost:9001> | il DVL, con la traccia sulla mappa |
| <http://localhost:8889/rov> | la camera di bordo (con Isaac) |

**Per fermare:** <kbd>Ctrl</kbd> + <kbd>C</kbd> nella finestra nera.

## 🌊 Cambia il mondo

Le opzioni si combinano: `pool.bat --preset turbid --preset strong`.

| Comando | Effetto |
|---|---|
| `pool.bat --preset light` | corrente leggera, 0,10 m/s |
| `pool.bat --preset strong` | corrente forte, 0,40 m/s |
| `pool.bat --preset gusty` | corrente a raffiche, 0,25 ± 0,08 m/s |
| `pool.bat --preset pool10` | vasca piccola, 10 × 10 m |
| `pool.bat --preset gate30` | mare aperto con un portone sommerso, 30 m d'acqua |
| `pool.bat --preset turbid` | acqua torbida, si vede fino a circa 6 m (Isaac) |
| `pool.bat --preset murky` | acqua molto torbida, circa 2,5 m (Isaac) |
| `pool.bat --gui` | apre la finestra 3D di Isaac (Isaac) |
| `pool.bat --view chase` | camera alle spalle del ROV (Isaac) |

<p align="center"><img src="/docs/windows/img/acqua.jpg" alt="La stessa vista con acqua limpida, turbid e murky" width="100%"><br><em>La stessa vista: limpida, <code>turbid</code>, <code>murky</code>. Immagini rese con Isaac su Linux, da questo stesso codice.</em></p>

**Mentre voli**, da un secondo Prompt dei comandi nella cartella del repo:

```bat
set PY=%LOCALAPPDATA%\uw\env\Scripts\python.exe
%PY% sim\tools\simctl.py current --speed 0.3 --dir 90 --ramp 3
%PY% sim\tools\simctl.py still --ramp 2
%PY% sim\tools\simctl.py stream --rate 5
```

In ordine: accende una corrente, ferma l'acqua, mostra la posizione vera del ROV. Prova ad accendere la corrente in `POSHOLD`. Il resto è in [docs/pool.md](/docs/pool.md).

## 🍓 HIL con la Raspberry Pi

ArduSub gira sulla **Raspberry Pi 5** con BlueOS, e il PC simula il ROV attorno a lei. Serve un cavo di rete diretto tra i due.

```bat
hil.bat setup     :: una volta: indirizzo del cavo, firewall, chiave SSH (chiede la password della Pi)
hil.bat check     :: cosa manca
hil.bat           :: avvia. È anche l'icona "HIL Raspberry"
hil.bat smoke     :: da una seconda finestra: controlla la Pi. Atteso: 11/11 passed
hil.bat fly       :: da una seconda finestra: volo automatico. Atteso: 13/13 checks passed
```

> [!WARNING]
> `hil.bat fly` **arma il veicolo**. Usalo solo con una Pi da banco, mai con una Pi collegata a motori veri.

Come si prepara la Pi: [docs/HIL_PI.md](/docs/HIL_PI.md).

## 🗺 Com'è fatto

```mermaid
flowchart LR
    subgraph W["🪟 Windows"]
        P["Fisica del ROV<br/>400 passi al secondo"]
        I["Isaac Sim<br/>scena 3D e camera<br/>(solo con RTX)"]
        C["Cockpit<br/>e gamepad"]
    end
    subgraph L["🐧 WSL2 + Docker"]
        S["ArduSub<br/>l'autopilota"]
        B["BlueOS"]
        D["Estensione DVL"]
        M["Server video"]
    end
    P <-->|"motori ⇄ sensori"| S
    P -->|"DVL simulato"| D
    S <-->|MAVLink| B
    D -->|velocità| B
    I -.->|video| M
    M -.-> B
    B <--> C
```

## 🐛 Bug classici

Prima mossa, sempre: `pool.bat --check`. Dice cosa manca e non cambia niente.

<details>
<summary><b>Durante l'installazione</b></summary>
<br>

| Cosa vedi | Perché | Cosa fare |
|---|---|---|
| `STOP virtualization is off` | è spenta nel BIOS | accendi *Intel VT-x* o *AMD SVM* nel BIOS, poi rilancia `install.bat` |
| `STOP Windows 10 build ...` | mancano aggiornamenti | Windows Update, poi rilancia |
| `download non riuscito` o `is not the expected file` | rete caduta, o un proxy che cambia i file | rilancia `install.bat` |
| una riga `STOP` dopo un permesso | hai risposto No, o la richiesta è scaduta | rilancia e rispondi Sì |
| dopo il riavvio non succede niente | Windows fa partire tardi i programmi al login | aspetta 3 minuti, poi doppio clic su `install.bat` in `%USERPROFILE%\underwater_ws` |
| `the WSL part did not finish` | di solito la rete, durante i download | rilancia: riprende da lì |

Il registro completo è in `%LOCALAPPDATA%\uw\install.log`.
</details>

<details>
<summary><b>All'avvio</b></summary>
<br>

| Cosa vedi | Perché | Cosa fare |
|---|---|---|
| una porta occupata (80, 8000, ...) | un altro programma la usa, spesso IIS o un server web | `pool.bat` dice quale: chiudilo e rilancia |
| `WSL picked the network ...` | WSL ha scelto la stessa rete dei container | riavvia Windows: ne sceglie un'altra |
| `nessun ambiente Isaac ... parto senza Isaac` | non è un errore | è così su ogni PC senza Isaac |
| il DVL non risponde su Windows 10 | hai lanciato `run_pool.bat` invece di `pool.bat`, o manca la regola del firewall | `pool.bat --check`, poi `pool.bat` |
</details>

<details>
<summary><b>In volo</b></summary>
<br>

| Cosa vedi | Perché | Cosa fare |
|---|---|---|
| Cockpit non trova il ROV | indirizzo sbagliato | *Settings → General → Global vehicle address* = `127.0.0.1` |
| il ROV si disarma dopo 3 secondi | Cockpit ha perso il focus e non manda più gli stick | attiva l'opzione che continua a mandare il joystick senza focus |
| `POSHOLD` rifiutato al primissimo avvio | ArduSub non ha ancora una posizione | aspetta un minuto e riprova |
| nessun video, la rotella gira | senza Isaac non c'è la camera | normale; con Isaac, il primo avvio compila per diversi minuti |
| `All available video stream IPs are being blocked` | Cockpit ricorda un indirizzo vecchio | *Close*. Se non basta: *Settings → Video*, svuota *Allowed WebRTC remote IP Addresses* |
| tutto al rallentatore | il PC è al limite (`rtf` sotto 0.95) | chiudi gli altri programmi; sul portatile, attacca la corrente |
</details>

Non è in elenco? Apri una [issue](https://github.com/sjckness/underwater_ws/issues) con `install.log` e la cartella `output\pool\test`. Dentro ci sono il nome del tuo utente e i percorsi del PC: guardali prima di pubblicarli. La guida lunga è in [deploy/hil/windows/pool/README.md](/deploy/hil/windows/pool/README.md).

## 🔄 Aggiornare e togliere

**Aggiornare:**

```bat
cd %USERPROFILE%\underwater_ws
git pull
install.bat
```

**Togliere tutto:**

1. `wsl --unregister Ubuntu-24.04`. **Cancella tutta quella Ubuntu**: non farlo se la usavi già per altro.
2. Elimina `%USERPROFILE%\underwater_ws`, `%LOCALAPPDATA%\uw` e le icone sul desktop.
3. Disinstalla Cockpit, Git e Python 3.11 da *Impostazioni → App*, se non ti servono.

## 🔬 Cosa è provato davvero

| | Stato |
|---|---|
| Windows 11, installazione da zero da GitHub e prova automatica 18/18 | ✅ in una macchina virtuale, dicembre 2026 |
| Cockpit: telemetria, e video con un'immagine di prova | ✅ nella stessa macchina |
| HIL con una Raspberry Pi simulata: `fly` 13/13, `smoke` 11/11 | ✅ nella stessa macchina |
| Windows 10 | 🟡 provata solo la sua rete (NAT), dentro Windows 11 |
| Isaac Sim su Windows con questo installer | 🟡 da provare; su Linux gira a 30 fps con una RTX 3080 |
| HIL da Windows con una Raspberry Pi vera | 🟡 da provare |

## 📜 Licenza e crediti

Il codice è rilasciato con licenza [Apache 2.0](/LICENSE). I programmi che l'installer scarica restano con la loro: [ArduPilot](https://github.com/ArduPilot/ardupilot) (GPL-3.0), [BlueOS](https://github.com/bluerobotics/BlueOS) e [Cockpit](https://github.com/bluerobotics/cockpit) (AGPL-3.0 o commerciale), [mediamtx](https://github.com/bluenviron/mediamtx) (MIT), NVIDIA Isaac Sim (licenza NVIDIA).

<details>
<summary>Modelli 3D nelle immagini</summary>
<br>

Il BlueROV2 viene da [BlueSim](https://github.com/bluerobotics/bluesim) di Blue Robotics (GPL-2.0). Gli oggetti, convertiti e riscalati:

- [Soccer Ball](https://sketchfab.com/3d-models/46c91864ef384158b0078e20bdbfe3e9) e [Backpack](https://sketchfab.com/3d-models/5655596f9efe47deb09df57a79b44e04) di typhomnt, CC-BY-4.0
- [Bike](https://sketchfab.com/3d-models/f256203558c24ea09385a861b917c75a) di krichwow, CC-BY-4.0
- [Water Bottle](https://sketchfab.com/3d-models/c002e2aa017d49ae8e6dbd295cca3914) di Microsoft, CC-BY-4.0
- [Canoe](https://sketchfab.com/3d-models/b2e32f87f5cc4d728404a62d6000f9ae) di BoatUS Foundation, CC-BY-4.0
- [Deep Diver](https://sketchfab.com/3d-models/a429a832e99641c4ad1d0bdd74d70fde) di Miguelangelo Rosario, CC-BY-4.0
- [Week 15 - Luggage Bake V2](https://sketchfab.com/3d-models/cd4dba634164441f850f42933885ea71) di KoteTheCat, CC-BY-4.0
- [Plastic Monobloc Chair 01](https://polyhaven.com/a/plastic_monobloc_chair_01) di Kuutti Siitonen, CC0
</details>

Il resto del progetto (sonar, dataset, ROS 2, il ROV vero) è nel [README generale](/README.md).
