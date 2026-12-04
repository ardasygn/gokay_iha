@echo off
chcp 65001 >nul
set "PYTHONUTF8=1"
set "PYTHONIOENCODING=utf-8"
title GOKAY IHA x AIKAMERA - Tam Otonom Sistem Baslatici (Gazebo-SITL Modu)
color 0B

echo ========================================================================================
echo          GOKAY IHA TAKIMI x AI KAMERA YER KONTROL ISTASYONU - TEK TIK BASLATICI
echo   1) Gazebo 3B Dunya  2) ArduCopter SITL  3) AIKamera Arayuzu  4) Gokay (--mode gazebo-sitl)
echo ========================================================================================
echo.

for %%I in ("%~dp0..") do set "ROOT_DIR=%%~fI\"
cd /d "%ROOT_DIR%"

if /I "%~1"=="multiprocess" (
    echo [MOD] Gazebo olmadan 5 Surecli ZeroMQ Mimarisi testi baslatiliyor...
    python "%ROOT_DIR%runtime\run_multiprocess.py" --mode multiprocess %2 %3 %4 %5
    goto :eof
)

set "GAZEBO_ARCH=multiprocess"
if /I "%~1"=="inproc" (
    set "GAZEBO_ARCH=inproc"
)

if defined GOKAY_WSL_DISTRO (
    set "WSL_DISTRO=%GOKAY_WSL_DISTRO%"
) else (
    set "WSL_DISTRO=Ubuntu-22.04"
)

echo [0/4] Onceki oturumlardan kalan eski WSL simule surecleri temizleniyor...
wsl -d %WSL_DISTRO% -u root -- pkill -f gokay_city_animator.py >nul 2>&1
wsl -d %WSL_DISTRO% -u root -- pkill -f arducopter >nul 2>&1
wsl -d %WSL_DISTRO% -u root -- pkill -f "gz sim" >nul 2>&1
timeout /t 2 /nobreak >nul

echo [1/4] Gazebo Harmonic 3B Fizik ve Pisti (iris_runway.sdf) baslatiliyor...
start "1 - GAZEBO 3B SIMULASYON" wsl -d %WSL_DISTRO% -- bash -lc "if [ -f \"$HOME/start_gazebo.sh\" ]; then bash \"$HOME/start_gazebo.sh\"; else export GZ_SIM_SYSTEM_PLUGIN_PATH=\"$HOME/ardupilot_gazebo/build:$GZ_SIM_SYSTEM_PLUGIN_PATH\"; export GZ_SIM_RESOURCE_PATH=\"$HOME/ardupilot_gazebo/models:$HOME/ardupilot_gazebo/worlds:$GZ_SIM_RESOURCE_PATH\"; export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA; cd \"$HOME\" && gz sim -v4 -r iris_runway.sdf; exec bash; fi"

echo       Gazebo sahnesinin yuklenmesi icin 7 saniye bekleniyor...
timeout /t 7 /nobreak >nul

echo [2/4] ArduCopter SITL Otopilot Sunucusu (Pixhawk 6C) baslatiliyor...
start "2 - ARDUCOPTER SITL OTOPILOT" wsl -d %WSL_DISTRO% -- bash -lc "if [ -f \"$HOME/start_sitl.sh\" ]; then bash \"$HOME/start_sitl.sh\"; else cd \"$HOME\" && \"$HOME/arducopter\" --model JSON --home -35.363261,149.165230,584,353; exec bash; fi"

echo       EKF3 ve GPS kilidinin oturmasi icin 8 saniye bekleniyor...
timeout /t 8 /nobreak >nul

echo [3/4] AI Kamera Yer Kontrol Istasyonu (aikamera.exe) proje klasorlerinde araniyor...
set "AIKAMERA_EXE="
if exist "%ROOT_DIR%aikamera\aikamera.exe" (
    set "AIKAMERA_EXE=%ROOT_DIR%aikamera\aikamera.exe"
) else if exist "%ROOT_DIR%apps\aikamera\aikamera.exe" (
    set "AIKAMERA_EXE=%ROOT_DIR%apps\aikamera\aikamera.exe"
) else if exist "%ROOT_DIR%aikamera.exe" (
    set "AIKAMERA_EXE=%ROOT_DIR%aikamera.exe"
) else if exist "%ROOT_DIR%apps\aikamera\0_source\aikamera.exe" (
    set "AIKAMERA_EXE=%ROOT_DIR%apps\aikamera\0_source\aikamera.exe"
) else if exist "%ROOT_DIR%apps\aikamera" (
    for /r "%ROOT_DIR%apps\aikamera" %%F in (aikamera.exe) do (
        if exist "%%~fF" set "AIKAMERA_EXE=%%~fF"
    )
)

if defined AIKAMERA_EXE (
    echo       Bulunan EXE: %AIKAMERA_EXE%
    start "3 - AI KAMERA ISTASYONU" "%AIKAMERA_EXE%"
) else (
    echo [!] BILGI: Klasorde derlenmis aikamera.exe bulunamadi, Python uzerinden devam ediliyor.
)

timeout /t 2 /nobreak >nul

echo [4/4] Gokay 5 Surecli ZeroMQ Otonom Gorev (^--arch %GAZEBO_ARCH%^), 3B Orman ve RTSP Kopruleri baslatiliyor...
echo.
if exist "%ROOT_DIR%simulation\gazebo_mission.py" (
    python "%ROOT_DIR%simulation\gazebo_mission.py" --mode gazebo-sitl --arch %GAZEBO_ARCH%
) else (
    python "%ROOT_DIR%gazebo_mission.py" --mode gazebo-sitl --arch %GAZEBO_ARCH%
)

echo.
echo ========================================================================================
echo Gorev tamamlandi veya durduruldu. Cikmak icin bir tusa basin...
pause >nul
