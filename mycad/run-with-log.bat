@echo off
setlocal
set "LOG=%TEMP%\MYcad-startup.log"
del "%LOG%" >nul 2>nul
echo Starting MYcad...
echo Startup log: "%LOG%"
start "" /wait "%~dp0mycad.exe"
set "EXIT_CODE=%ERRORLEVEL%"
echo.
echo MYcad exit code: %EXIT_CODE%
if exist "%LOG%" (
  echo.
  echo ===== MYcad startup log =====
  type "%LOG%"
  echo ===== End of log =====
) else (
  echo No startup log was created.
)
echo.
pause
