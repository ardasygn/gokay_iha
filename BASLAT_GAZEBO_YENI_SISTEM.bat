@echo off
chcp 65001 >nul
title GOKAY IHA x AIKAMERA - Yeni Native C11/C++20 Baslatici (Gazebo-SITL Modu)
color 0B

echo ========================================================================================
echo    GOKAY IHA TAKIMI x AI KAMERA YER KONTROL ISTASYONU - YENI NATIVE C11/C++20 BASLATICI
echo   1) Gazebo 3B Dunya   2) ArduCopter SITL   3) AIKamera (.NET)   4) Gokay C11/C++20 Beyin
echo ========================================================================================
echo.

set "ROOT_DIR=%~dp0"
if "%ROOT_DIR:~-1%"=="\" set "ROOT_DIR=%ROOT_DIR:~0,-1%"
cd /d "%ROOT_DIR%"

if defined GOKAY_WSL_DISTRO (
    set "WSL_DISTRO=%GOKAY_WSL_DISTRO%"
) else (
    set "WSL_DISTRO=Ubuntu-22.04"
)

set "ALGO_ARG=waypoint"
set "MODE_ARG=mode1"
set "ALT_ARG=10.0"
set "REBUILD_FLAG=0"
if /I "%~1"=="rebuild" set "REBUILD_FLAG=1"
if /I "%~1"=="lawnmower" set "ALGO_ARG=lawnmower"
if /I "%~1"=="spiral" set "ALGO_ARG=spiral"

echo [0/4] Onceki WSL simule surecleri temizleniyor ve C11/C++20 ikilileri kontrol ediliyor...
wsl -d %WSL_DISTRO% -- pkill -f gokay_gazebo_sitl >nul 2>&1
wsl -d %WSL_DISTRO% -- pkill -f arducopter >nul 2>&1
wsl -d %WSL_DISTRO% -- pkill -f "gz sim" >nul 2>&1
timeout /t 1 /nobreak >nul

wsl -d %WSL_DISTRO% --cd "%ROOT_DIR%" -- bash -c "sed -i 's/\r$//' scripts/*.sh gazebo/gokay_sitl.parm"
wsl -d %WSL_DISTRO% -- test -x /var/tmp/gokay_clean_build/gokay_gazebo_sitl
if errorlevel 1 set "REBUILD_FLAG=1"
if "%REBUILD_FLAG%"=="1" (
    wsl -d %WSL_DISTRO% --cd "%ROOT_DIR%" -- bash scripts/build_native_wsl.sh --no-tests
    if errorlevel 1 (
        echo [!] HATA: WSL C11/C++20 derlemesi basarisiz oldu!
        pause
        exit /b 1
    )
)

echo [1/4] Gazebo Harmonic 3B Fizik ve Orman/Pist Sahnesi (gokay_mission_world.sdf) baslatiliyor...
start "1 - GAZEBO 3B SIMULASYON" wsl -d %WSL_DISTRO% --cd "%ROOT_DIR%" -- bash scripts/launch_gazebo_gui.sh

echo       Gazebo sahnesinin yuklenmesi icin 7 saniye bekleniyor...
timeout /t 7 /nobreak >nul

echo [2/4] ArduCopter SITL Otopilot Sunucusu (Pixhawk 6C) baslatiliyor...
start "2 - ARDUCOPTER SITL OTOPILOT" wsl -d %WSL_DISTRO% --cd "%ROOT_DIR%" -- bash scripts/launch_arducopter_sitl.sh

echo       EKF3 ve GPS kilidinin oturmasi icin 6 saniye bekleniyor...
timeout /t 6 /nobreak >nul

echo [3/4] AI Kamera Yer Kontrol Istasyonu (aikamera.exe) kontrol ediliyor...
set "AIKAMERA_EXE="
for /r "%ROOT_DIR%\apps\aikamera" %%F in (aikamera.exe) do (
    if exist "%%~fF" set "AIKAMERA_EXE=%%~fF"
)
if not defined AIKAMERA_EXE (
    echo       aikamera.exe bulunamadi, dotnet build ile derleniyor...
    dotnet build "%ROOT_DIR%\apps\aikamera\0_source\aikamera.csproj" --nologo -c Debug
    for /r "%ROOT_DIR%\apps\aikamera" %%F in (aikamera.exe) do (
        if exist "%%~fF" set "AIKAMERA_EXE=%%~fF"
    )
)

if defined AIKAMERA_EXE (
    echo       Bulunan EXE: %AIKAMERA_EXE%
    start "3 - AI KAMERA ISTASYONU" "%AIKAMERA_EXE%"
) else (
    echo [!] UYARI: aikamera.exe olusturulamadi; yalnizca native terminal paneli aciliyor.
)

timeout /t 2 /nobreak >nul

echo [4/4] Gokay Yeni Native C11/C++20 Ucus Beyni baslatiliyor (Interaktif Kontrol Menusu)...
echo.
wsl -d %WSL_DISTRO% --cd "%ROOT_DIR%" -- bash scripts/launch_gokay_brain.sh %MODE_ARG% %ALGO_ARG% %ALT_ARG%

echo.
echo [*] Temizlik yapiliyor (Gazebo ve ArduCopter pencereleri kapatiliyor)...
wsl -d %WSL_DISTRO% -- pkill -f gokay_gazebo_sitl >nul 2>&1
wsl -d %WSL_DISTRO% -- pkill -f arducopter >nul 2>&1
wsl -d %WSL_DISTRO% -- pkill -f "gz sim" >nul 2>&1
echo ========================================================================================
echo Gorev ve oturum sonlandirildi. Cikmak icin bir tusa basin...
pause >nul
