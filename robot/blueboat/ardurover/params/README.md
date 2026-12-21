# Parametri di ArduRover (BlueBoat)

`BlueBoat120.params` è il file **ufficiale** di Blue Robotics, non un nostro export: scaricato il 2026-12-21 da
`Blueos-Parameter-Repository/params/ardupilot/ArduRover/4.7/Navigator/BlueBoat120.params` (951 righe, testata
`# Vehicle: Surface Boat`, `# Platform: navigator`, 2026-07-21). Sta qui come riferimento: è la fonte dei valori
marcati `[BB-PARM]` in `deploy/hil/pi/blueboat.parm` e in `vehicles/blueboat/vehicle.yaml`.

`deploy/hil/pi/blueboat.parm` **non** è questo file: contiene solo frame, servo, velocità e i parametri del
simulatore, perché le calibrazioni di una barca vera (IMU, bussola, batteria, RC) su SITL descriverebbero sensori
che non esistono.

Gli export di una barca vera, quando ci sarà, seguono la convenzione di `robot/bluerov2/ardusub/params/README.md`:
un file per stato, `AAAA-MM-GG_<motivo>.params`, mai sovrascritto.
