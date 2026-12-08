@echo off
rem Cambia la simulazione mentre gira, da una seconda finestra (docs/pool.md, "Canale di controllo"). Esempi:
rem   sim.bat current --speed 0.3 --dir 90 --ramp 3     corrente di 0,3 m/s verso +y, raggiunta in 3 s
rem   sim.bat still --ramp 2                            acqua ferma
rem   sim.bat stream --rate 5                           posizione vera e velocita', Ctrl+C ferma
setlocal
set PYTHONUTF8=1
set "UW_PY=%LOCALAPPDATA%\uw\env\Scripts\python.exe"
if exist "%UW_PY%" goto :go
if not defined ISAAC_ENV set "ISAAC_ENV=F:\envs\isaac"
set "UW_PY=%ISAAC_ENV%\Scripts\python.exe"
if not exist "%UW_PY%" (
  echo [sim] nessun Python in %LOCALAPPDATA%\uw\env: lancia prima install.bat
  exit /b 1
)
:go
"%UW_PY%" "%~dp0sim\tools\simctl.py" %*
endlocal & exit /b %ERRORLEVEL%
