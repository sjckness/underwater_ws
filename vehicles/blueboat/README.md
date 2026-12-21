# BlueBoat

Catamarano di superficie di Blue Robotics: 2 × M200 a poppa, ArduRover `FRAME_CLASS 2` (skid steering).
`vehicle.yaml` è lo stesso modello Fossen del ROV, letto con `surface_model=True`: la spinta di galleggiamento
scala con la frazione di scafo immersa, quindi la barca galleggia da sola senza codice nuovo.

La provenienza di **ogni** valore è nel commento accanto al valore in `vehicle.yaml`, con i tag
`V` / `CAD` / `DERIVED` / `UNVERIFIED` / `GUESS` e i riferimenti elencati nella testata del file
(`[BB-DS] [BB-WEB] [M200] [BB-PARM] [ASTRA] [SYSID] [CAD]`). Qui ci sono solo i punti che un lettore deve
conoscere prima di fidarsi di una misura.

## Da dove viene il modello

| Grandezza | Valore | Fonte |
|---|---|---|
| massa | 26,4 kg | `V` [ASTRA]: la massa usata nell'identificazione (a secco il catalogo dà 14,5 kg: i 26,4 kg sono la barca allestita) |
| `X_u`, `X_uu` | 0, −7,77 N s²/m² | `V` [ASTRA] |
| `N_r`, `N_rr` | −2,46, −9,01 | `V` [ASTRA] |
| `Y_v`, `Y_vv` | −54,89, −114,30 | `V` [SYSID], **altra barca e altra identificazione**: è l'unica fonte per lo sway |
| `I_xx`, `I_zz` | 1,0, 4,5 kg m² | `V` [ASTRA] |
| rigidezza di rollio | 220,5 N m/rad | `V` [ASTRA], scritta come `r_b` equivalente (sotto) |
| interasse dei motori | 0,59 m | `CAD`: misurato sull'STL ufficiale (PUB-BR-101447_RevA), non è pubblicato da nessuna parte in testo |
| altezza dello scafo | 0,40 m | `CAD` + controllo incrociato col bordo libero (160 mm) e il pescaggio massimo (320 mm) di catalogo |
| spinta M200 | 40,2 N avanti, 25,1 N indietro | `V` [BB-DS] 8,2 kgf totali / 2 e `MOT_THST_ASYM 1.6` [BB-PARM] |
| canali e verso | SERVO1 → 0, SERVO3 → 2, `reversed` | `V` [BB-PARM] `SERVO1_FUNCTION 74`, `SERVO3_FUNCTION 73`, `SERVO3_REVERSED 1` |

Controllo incrociato della velocità: `sqrt(2 × 40,2 / 7,77) = 3,2 m/s` contro i 3 m/s di catalogo
(`tests/boat/test_blueboat.py`).

## Limiti noti

- **Il raddrizzamento di un catamarano non è quello di un ROV.** `dynamics.restoring()` ricava il momento solo
  da `r_b` sopra `r_g`, mentre su un catamarano viene dal piano di galleggiamento. `r_b_frd_m[2] = −0,8517 m` è
  il braccio **equivalente** che riproduce i 220,5 N m/rad di [ASTRA], non una quota geometrica: lo scafo non è
  alto 85 cm. Il prezzo è che la stessa rigidezza finisce nel beccheggio, che su 1,2 m di scafo è in realtà molto
  più rigido. Senza onde nella scena non cambia quello che si vede.
- **Massa aggiunta a zero, apposta.** [ASTRA] dice che la sua `M` porta solo l'inerzia del corpo rigido, senza
  matrice di massa aggiunta separata: i 26,4 kg la assorbono già. Sommarne altra la conterebbe due volte.
- **Heave, rollio e beccheggio non sono identificati da nessuna delle due fonti.** `Z_w` e `M_q` sono `GUESS`,
  scelti critici (ζ = 1) perché non oscillino; `K_p` è lo smorzamento totale di rollio di [ASTRA].
- `x` e `z` dei motori sono `GUESS`: il CAD pubblico dell'intera barca non contiene i motori (assieme separato
  `M200_BB120`). Cambiano solo il piccolo accoppiamento in beccheggio di una richiesta di surge, non il momento
  di imbardata.
- `t200.voltage_exponent` è `null` (`# TODO`): la curva PWM → spinta dell'M200 è pubblicata solo come immagine.
