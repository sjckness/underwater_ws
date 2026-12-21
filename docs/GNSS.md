# GNSS RTK: il ricevitore ZED-F9P

SparkFun GPS-RTK-SMA (u-blox ZED-F9P) con correzioni NTRIP. Il codice viene da
[gnss_lab](https://github.com/sjckness/gnss_lab) (commit `46a226c`) e sta in `vehicles/common/gnss/`.

## Uso (ricevitore attaccato a questa macchina, o simulato)

```bash
python -m uw gnss live --sim                 # senza hardware: dashboard su http://127.0.0.1:18080
python -m uw gnss live --ntrip               # F9P vero con correzioni
python -m uw gnss live --target hil-pi       # F9P attaccato alla Pi, letto via SSH (si può aggiungere --ntrip)
python -m uw gnss mounts                     # i mountpoint del caster
python -m uw gnss analyze ~/data/gnss/SESSIONE [--filter fixed] [--skip 60] [--ref LAT LON H_ELL]
```

Prova RTK senza internet: `python3 sim/tools/fake_caster.py`, e in `gnss.local`
`ntrip: {host: localhost, port: 2102, mount: TEST}`.

## Configurazione

`deploy/hil/gnss/gnss.example`, con `gnss.local` (fuori da git) fuso sopra. **Indirizzo del caster, utente e
password vanno solo in `gnss.local`**: questo repository è pubblico. Per lo stesso motivo non va messa in git la
posizione misurata del banco (`vehicle.geo` resta un segnaposto nel preset).

Serve essere nel gruppo `dialout`. ModemManager, se attivo, interroga le `ttyACM*` appena collegate.

## Cosa si legge

Per ogni sessione: `raw.ubx` (per PPK), `pos.csv`, `session.json`. Oltre a posizione, fix e accuratezze:

| Misura | Da | Dove |
|---|---|---|
| età delle correzioni (intervallo in s) | NAV-PVT | dashboard, `pos.csv` `corr_age` |
| base usata e distanza | NAV-RELPOSNED | dashboard, `pos.csv` `base_m` |
| antenna e disturbi | MON-RF | dashboard |
| tempo al primo fix, float, fixed; tempo per stato; perdite del fixed | ogni epoca | dashboard, `analyze` |

Lo stato dell'antenna può risultare `unknown`: il supervisore d'antenna del ricevitore non lo rileva su ogni
scheda.

Una partenza fallita (porta HTTP occupata, seriale già aperta, nessun ricevitore) non lascia cartelle di sessione.

## Da fare

- Ponte `GPS_INPUT` verso ArduRover, e il confronto UBX grezzo / `GPS_RAW_INT` / `GLOBAL_POSITION_INT`.
- Estensione `uw.gnss` sulla Pi, profili `sim` e `gnss` (`docs/prompt_blueboat_tpad.md`).
- La prova della catena UBX -> EKF -> Cockpit (le altre cinque le fa `uw gnss check`).

Le coordinate di SPIN3 sono ETRF2000: rispetto a WGS84 di oggi lo scarto è quasi di un metro (la placca si
muove di qualche centimetro l'anno dal 1989). Le prove di precisione e accuratezza: [GNSS_CHECK.md](GNSS_CHECK.md).
