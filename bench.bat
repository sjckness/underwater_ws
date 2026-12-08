@echo off
rem Quanto va bene questo PC per il simulatore, in circa 3 minuti (pool.bat --bench). Doppio clic, dopo install.bat.
rem Dice TOO SLOW (sotto il minimo), AT THE LIMIT, GOOD o EXCELLENT. Con Isaac installato misura anche i suoi fps.
setlocal
call "%~dp0pool.bat" --bench %*
set "RC=%ERRORLEVEL%"
if "%RC%"=="0" if not defined UW_NO_PAUSE pause
endlocal & exit /b %RC%
