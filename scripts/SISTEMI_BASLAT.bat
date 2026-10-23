@echo off
title GOKAY IHA x AIKAMERA - Tam Otonom Sistem Baslatici
color 0B

echo ========================================================================================
echo          GOKAY IHA TAKIMI x AI KAMERA YER KONTROL ISTASYONU - TEK TIK BASLATICI
echo   1) Gazebo 3B Dunya  2) ArduCopter SITL  3) AIKamera Arayuzu  4) Gokay Otonom + RTSP
echo ========================================================================================
echo.

cd /d "%~dp0"

echo [0/4] Onceki oturumlardan kalan eski WSL simule surecleri temizleniyor...
wsl -d Ubuntu-22.04 -u root -- pkill -f arducopter >nul 2>&1
wsl -d Ubuntu-22.04 -u root -- pkill -f "gz sim" >nul 2>&1
timeout /t 2 /nobreak >nul

echo [1/4] Gazebo Harmonic 3B Fizik ve Pisti (iris_runway.sdf) baslatiliyor...
start "1 - GAZEBO 3B SIMULASYON" wsl -d Ubuntu-22.04 -- bash /home/arda/start_gazebo.sh

echo       Gazebo sahnesinin yuklenmesi icin 7 saniye bekleniyor...
timeout /t 7 /nobreak >nul

echo [2/4] ArduCopter SITL Otopilot Sunucusu (Pixhawk 6C) baslatiliyor...
start "2 - ARDUCOPTER SITL OTOPILOT" wsl -d Ubuntu-22.04 -- bash /home/arda/start_sitl.sh

echo       EKF3 ve GPS kilidinin oturmasi icin 8 saniye bekleniyor...
timeout /t 8 /nobreak >nul

echo [3/4] AI Kamera Yer Kontrol Istasyonu (aikamera.exe) aciliyor...
set "AIKAMERA_EXE="
if exist "%~dp0apps\aikamera\aikamera.exe" (
    set "AIKAMERA_EXE=%~dp0apps\aikamera\aikamera.exe"
) else if exist "C:\Users\Arda\Desktop\aikamera.exe" (
    set "AIKAMERA_EXE=C:\Users\Arda\Desktop\aikamera.exe"
) else if exist "C:\Users\Arda\source\repos\aikamera\Release_TekExe\aikamera.exe" (
    set "AIKAMERA_EXE=C:\Users\Arda\source\repos\aikamera\Release_TekExe\aikamera.exe"
) else if exist "C:\Users\Arda\source\repos\aikamera\aikamera\bin\Debug\net9.0-windows10.0.19041.0\aikamera.exe" (
    set "AIKAMERA_EXE=C:\Users\Arda\source\repos\aikamera\aikamera\bin\Debug\net9.0-windows10.0.19041.0\aikamera.exe"
)

if defined AIKAMERA_EXE (
    echo       Bulunan EXE: %AIKAMERA_EXE%
    start "3 - AI KAMERA ISTASYONU" "%AIKAMERA_EXE%"
) else (
    echo [!] UYARI: aikamera.exe bulunamadi.
)

timeout /t 2 /nobreak >nul

echo [4/4] Gokay Otonom Gorev, 3B Orman, MediaMTX RTSP Yayini ve UDP Kopruleri baslatiliyor...
echo.
if exist "simulation\gazebo_mission.py" (
    python simulation\gazebo_mission.py
) else (
    python gazebo_mission.py
)

echo.
echo ========================================================================================
echo Gorev tamamlandi veya durduruldu. Cikmak icin bir tusa basin...
pause >nul
