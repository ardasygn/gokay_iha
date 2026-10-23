#!/bin/bash
set -e
export DEBIAN_FRONTEND=noninteractive

echo "=== 1. Paket Listeleri Guncelleniyor ==="
echo arda | sudo -S apt-get update -y

echo "=== 2. Temel Gelistirme Paketleri Kuruluyor ==="
sudo apt-get install -y --no-install-recommends \
    lsb-release wget curl gnupg git build-essential cmake python3-pip python3-dev

echo "=== 3. Gazebo Harmonic Resmi Deposu Ekleniyor ==="
sudo wget https://packages.osrfoundation.org/gazebo.gpg -O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null

echo "=== 4. Gazebo Harmonic (Simulasyon ve Fizik Motoru) Kuruluyor ==="
sudo apt-get update -y
sudo apt-get install -y gz-harmonic

echo "=== 5. MAVLink ve Destek Kutuphaneleri Kuruluyor ==="
pip3 install --no-cache-dir pymavlink numpy

echo "=== TEST: Gazebo Surum Kontrolu ==="
gz sim --version
echo "=== KURULUM TAMAMLANDI ==="
