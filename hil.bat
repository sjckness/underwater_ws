@echo off
rem L'HIL con la Raspberry Pi da banco, da un PC Windows (docs/HIL_PI.md, "Da Windows"). Prima install.bat.
rem   hil.bat setup     una volta: indirizzo 192.168.2.1 sul cavo della Pi, firewall, chiave SSH
rem   hil.bat           (doppio clic) fisica qui, ArduSub sulla Pi; Ctrl+C ferma tutto
rem   hil.bat fly       volo automatico, da una seconda finestra. ARMA il veicolo simulato
rem   hil.bat check     cosa manca; status, smoke, measure, ... come `uw hil pi`
setlocal
set PYTHONUTF8=1
set "UW_PY=%LOCALAPPDATA%\uw\env\Scripts\python.exe"
if exist "%UW_PY%" goto :go
if not defined ISAAC_ENV set "ISAAC_ENV=F:\envs\isaac"
set "UW_PY=%ISAAC_ENV%\Scripts\python.exe"
if not exist "%UW_PY%" (
  echo [hil] nessun Python in %LOCALAPPDATA%\uw\env: lancia prima install.bat
  pause
  exit /b 1
)
:go
"%UW_PY%" "%~dp0deploy\hil\windows\hil_up.py" %*
set "RC=%ERRORLEVEL%"
if not "%RC%"=="0" if not defined UW_NO_PAUSE pause
endlocal & exit /b %RC%
