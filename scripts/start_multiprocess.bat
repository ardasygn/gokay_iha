@echo off
chcp 65001 >nul
set "PYTHONUTF8=1"
set "PYTHONIOENCODING=utf-8"
title GOKAY IHA - Cok Surecli ZeroMQ Otonomi Baslatici

for %%I in ("%~dp0..") do set "ROOT_DIR=%%~fI\"
cd /d "%ROOT_DIR%"

echo ========================================================================================
echo   GOKAY IHA TAKIMI - COK SURECLI ZEROMQ MIMARISI (vision, mavlink, flight_core, watchdog, gcs)
echo ========================================================================================
python "%ROOT_DIR%runtime\run_multiprocess.py" --mode multiprocess %*
pause
