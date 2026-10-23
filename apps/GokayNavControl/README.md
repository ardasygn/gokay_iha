# GÖKAY NavControl (.NET MAUI Cross-Platform GCS)

GÖKAY İHA Takımı için geliştirilmiş, modern ve hafif çapraz platform Yer Kontrol İstasyonu (Ground Control Station).

##  Desteklenen Platformlar
- **Android:** Android 7.0+ (API 24+)
- **Windows:** Windows 10 (19041+) / Windows 11

##  Temel Özellikler
- **Canlı Telemetri & HUD:** MAVLink UDP (Port 14550) üzerinden irtifa, hız, batarya, uydu sayısı ve pusula verisi takibi.
- **Canlı Video:** MediaMTX RTSP / HLS yayınlarını düşük gecikmeyle oynatan WebView oynatıcı.
- **Google Maps Drone Takibi:** Canlı 3B harita üzerinde İHA rotası, anlık konumu, hız vektörü ve uçuş izi çizimi.
- **Uçuş Modları & Kumanda:** Otonom görev (GUIDED), LOITER, 10m otomatik kalkış (TAKEOFF), iniş (LAND) ve eve dönüş (RTL) komutları.

##  Derleme ve Çalıştırma

### Gereksinimler
- [.NET 11.0 SDK](https://dotnet.microsoft.com/download)
- Visual Studio 2022 / 2025 (.NET MAUI iş yükü ile) veya `dotnet` CLI

### Windows Üzerinde Çalıştırma
```powershell
dotnet build -t:Run -f net11.0-windows10.0.19041.0
```

### Android APK Derleme
```powershell
dotnet publish -f net11.0-android -c Release
```
