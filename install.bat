@echo off
rem Installa il simulatore su un PC Windows 10 o 11: doppio clic. Vale da dentro il repo oppure da solo (scarica il resto da
rem GitHub). Opzioni e dettagli: deploy\hil\windows\install.ps1 (-Isaac, -Check, -NoCockpit, -NoShortcuts, -NoBench).
rem UW_BRANCH: il branch da cui scarica. Con il merge in main diventa main.
setlocal
if not defined UW_BRANCH set "UW_BRANCH=windows11"
set "PS1=%~dp0deploy\hil\windows\install.ps1"
if exist "%PS1%" goto :go
set "PS1=%TEMP%\uw_install.ps1"
echo [install] scarico l'installer da GitHub ^(branch %UW_BRANCH%^)
curl.exe -fsSL -o "%PS1%" https://raw.githubusercontent.com/sjckness/underwater_ws/%UW_BRANCH%/deploy/hil/windows/install.ps1
if errorlevel 1 (
  echo [install] download non riuscito: controlla la rete
  if not defined UW_NO_PAUSE pause
  exit /b 1
)
:go
powershell -NoProfile -ExecutionPolicy Bypass -File "%PS1%" %*
set "RC=%ERRORLEVEL%"
if not defined UW_NO_PAUSE pause
endlocal & exit /b %RC%
