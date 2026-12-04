# AI Kamera İstasyonu (WPF Ground Control Station)

GÖKAY İHA Takımı için geliştirilmiş, yapay zeka destekli yer kontrol istasyonu ve plaka/araç tespit yazılımı.

##  Özellikler

- **Canlı Video & Telemetri:** MediaMTX üzerinden RTSP H.264 canlı video yayını ve MAVLink telemetri izleme.
- **Yapay Zeka Nesne ve Plaka Tespiti:** YOLOv8 ONNX çıkarım motoru (DirectML hızlandırmalı) ile araç ve plaka tespiti.
- **Tesseract OCR:** Tespit edilen araç plakalarının otomatik karakter tanıma ile okunması.
- **Upscayl Süper Çözünürlük:** Düşük çözünürlüklü görüntülerin NCNN tabanlı yapay zeka modelleri (UltraSharp, High-Fidelity) ile 4x netleştirilmesi.
- **Google Maps Drone Takibi:** WebView2 entegrasyonu ile canlı 3B harita üzerinde İHA konumu, rotası ve telemetrisi.
- **RF Spektrum Analizörü:** ESP32 tabanlı RF spektrum izleme ve jammer tespit paneli.

---

##  Kaynak Koddan Derleme (Build from Source)

Uygulamanın kaynak kodları `0_source/` dizinindedir.

### Gereksinimler
- Windows 10 / 11 (64-bit)
- [.NET 9.0 veya .NET 11.0 SDK](https://dotnet.microsoft.com/download)
- Visual Studio 2022 / 2025 (WPF iş yükü ile) veya `dotnet` CLI

### Derleme Adımları
```powershell
cd 0_source

# Bağımlılıkları geri yükle
dotnet restore

# Tek dosya bağımsız (self-contained) çalıştırılabilir dosya olarak derle:
dotnet publish -c Release -r win-x64 --self-contained true -p:PublishSingleFile=true
```

Derlenen `aikamera.exe` dosyası `0_source/bin/Release/net9.0-windows10.0.19041.0/win-x64/publish/` klasöründe oluşacaktır.

---

##  Hazır İndirilebilir Sürümler (Releases)

GitHub dosya boyutu sınırları (100 MB) nedeniyle derlenmiş büyük ikili dosya (`aikamera.exe` ~424 MB) Git deposunda tutulmamaktadır. Hazır derlenmiş sürümü GitHub sayfasındaki **Releases** bölümünden doğrudan indirebilirsiniz.
