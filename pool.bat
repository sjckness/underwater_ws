@echo off
rem La vasca prove su Windows con un comando (M12): controlli, installazione la prima volta, modelli 3-D, Cockpit,
rem poi deploy\hil\windows\pool\run_pool.bat. Doppio clic, oppure da CMD:
rem   pool.bat                  headless (il video va in Cockpit)
rem   pool.bat --gui            con la finestra di Isaac
rem   pool.bat --no-isaac       senza Isaac ne' GPU: fisica, ArduSub, BlueOS, DVL e Cockpit, ma niente camera
rem   pool.bat --test           senza Isaac: tutto su, volo automatico (18 controlli), rapporto in output\pool\test
rem   pool.bat --bench          quanto va bene questo PC, in circa 3 minuti (anche: bench.bat)
rem   pool.bat --check          dice solo cosa manca, non cambia niente
rem   pool.bat --preset turbid  ogni altra opzione va a `uw pool`
rem La prima volta su un PC nuovo: install.bat. Guida: deploy\hil\windows\pool\README.md.
rem ISAAC_ENV (F:\envs\isaac) e UW_WSL_DISTRO (Ubuntu-24.04) si cambiano dalla shell che lo lancia. Senza un ambiente
rem Isaac parte da solo con --no-isaac, con il Python di install.bat (%LOCALAPPDATA%\uw\env).
setlocal
set PYTHONUTF8=1
set "NOISAAC="
if not defined ISAAC_ENV set "ISAAC_ENV=F:\envs\isaac"
set "UW_PY=%ISAAC_ENV%\Scripts\python.exe"
if exist "%UW_PY%" goto :go
set "UW_PY=%LOCALAPPDATA%\uw\env\Scripts\python.exe"
if not exist "%UW_PY%" (
  echo [pool] nessun Python ne' in %ISAAC_ENV% ne' in %LOCALAPPDATA%\uw\env: lancia prima install.bat
  pause
  exit /b 1
)
echo [pool] nessun ambiente Isaac in %ISAAC_ENV%: parto senza Isaac ^(--no-isaac^)
set "NOISAAC=--no-isaac"
:go
"%UW_PY%" "%~dp0deploy\hil\windows\pool\pool_up.py" %NOISAAC% %*
set "RC=%ERRORLEVEL%"
if not "%RC%"=="0" if not defined UW_NO_PAUSE pause
endlocal & exit /b %RC%
