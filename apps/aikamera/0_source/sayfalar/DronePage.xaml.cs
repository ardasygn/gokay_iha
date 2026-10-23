using aikamera.motorlar;
using Microsoft.Win32;
using OpenCvSharp;
using sayfalar;
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Runtime.InteropServices;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Threading;
//rtsp://kamera.ardas.online:8554/live/kamera
namespace aikamera
{
    public partial class DroneWindow : System.Windows.Window
    {
       
        private static readonly SolidColorBrush GreenBrush = CreateFrozenBrush("#238636");
        private static readonly SolidColorBrush RedBrush = CreateFrozenBrush("#DA3633");
        private static readonly SolidColorBrush PurpleBrush = CreateFrozenBrush("#8B5CF6");
        private static readonly SolidColorBrush IndigoBrush = CreateFrozenBrush("#6366F1");
        private static readonly SolidColorBrush AmberBrush = CreateFrozenBrush("#F59E0B");

        private static SolidColorBrush CreateFrozenBrush(string hex)
        {
            var brush = (SolidColorBrush)new BrushConverter().ConvertFromString(hex)!;
            brush.Freeze();
            return brush;
        }

        // ============================================================
        // KAMERA
        // ============================================================

        public bool kayit = false;

        private volatile bool durum = false;
        private volatile bool _isPaused = false;
        private volatile bool _canliAiAktif = false;

        public static bool butondami = false;

        private VideoCapture? _capture;
        private readonly object _captureLock = new object();

        private CancellationTokenSource? _cameraCts;
        private Task? _readerTask;
        private Task? _consumerTask;

        // İki Katmanlı Zero-Lag / Ring Pipeline Senkronizasyonu
        private int _wantFrame = 1; // 1 = Consumer yeni kare istiyor, 0 = meşgul/atla
        private readonly AutoResetEvent _frameReady = new AutoResetEvent(false);
        private readonly object _latestLock = new object();
        private Mat? _latestFrame;
        private Mat? _spareFrame;

        private int _kameraGenislik = 1920;
        private int _kameraYukseklik = 1080;
        private double _captureFps = 30.0;

        // Canlı Telemetri Sayaçları
        private long _readerFrameCount = 0;
        private long _consumerFrameCount = 0;
        private long _renderFrameCount = 0;
        private long _droppedFrameCount = 0;
        private double _lastGrabMs = 0;
        private DispatcherTimer? _telemetryTimer;
        private long _prevReaderCount = 0;
        private long _prevConsumerCount = 0;
        private long _prevRenderCount = 0;
        private long _prevDroppedCount = 0;

        private int _dondurmeAcisi = 0;
        private Mat? _dondurulmusKare;

        public static string secilenYolai = string.Empty;

        // ============================================================
        // WPF RENDER
        // ============================================================

        private readonly object _renderLock = new object();

        private byte[]? _renderBufferA;
        private byte[]? _renderBufferB;

        private int _frontBufferIndex = 0;
        private int _renderWidth;
        private int _renderHeight;
        private int _renderStride;

        private long _renderVersion = 0;
        private int _renderPending = 0;

        private WriteableBitmap? _writeableBitmap;

        // ============================================================
        // AI
        // ============================================================

        private readonly PlakaTespitMotoru _plakaMotoru = new PlakaTespitMotoru();

        private readonly HashSet<string> _okunanPlakalar =
            new HashSet<string>();

        private readonly object _canliKareLock = new object();
        private Mat? _canliKareHub;

        private CancellationTokenSource? _aiCts;
        private Task? _aiTask;

        private readonly object _aiLifecycleLock = new object();

        // ============================================================
        // VİDEO KAYDI
        // ============================================================

        private readonly object _recordingLock = new object();

        private BlockingCollection<Mat>? _recordingQueue;
        private Task? _recordingTask;
        private VideoWriter? _videoWriter;

        private const int RecordingQueueCapacity = 4;

        // ============================================================
        // CONSTRUCTOR
        // ============================================================

        public DroneWindow()
        {
            // MediaMTX / FFmpeg düşük gecikme ayarları (Zero-Lag RTSP Flush + 5s Timeout)
            Environment.SetEnvironmentVariable(
                "OPENCV_FFMPEG_CAPTURE_OPTIONS",
                "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay|max_delay;0|reorder_queue_size;0|probesize;32|analyzeduration;0|fpsprobesize;0|stimeout;5000000"
            );

            InitializeComponent();

            secenekler.Visibility = Visibility.Hidden;
            InitTelemetryTimer();
        }

        private void InitTelemetryTimer()
        {
            _telemetryTimer = new DispatcherTimer
            {
                Interval = TimeSpan.FromSeconds(1)
            };
            _telemetryTimer.Tick += (s, e) =>
            {
                if (!durum) return;

                long rCount = Interlocked.Read(ref _readerFrameCount);
                long cCount = Interlocked.Read(ref _consumerFrameCount);
                long renCount = Interlocked.Read(ref _renderFrameCount);
                long dropCount = Interlocked.Read(ref _droppedFrameCount);

                long rFps = rCount - _prevReaderCount;
                long cFps = cCount - _prevConsumerCount;
                long renFps = renCount - _prevRenderCount;
                long dropDiff = dropCount - _prevDroppedCount;

                _prevReaderCount = rCount;
                _prevConsumerCount = cCount;
                _prevRenderCount = renCount;
                _prevDroppedCount = dropCount;

                double grabMs = _lastGrabMs;
                double aiMs = _plakaMotoru.SonInferenceSuresiMs;
                string gpu = _plakaMotoru.GpuInfo;

                if (TxtAltSolBilgi != null)
                {
                    TxtAltSolBilgi.Text = $"Canlı Akış | {gpu} | Grab: {grabMs:F1}ms | AI: {aiMs:F1}ms";
                }

                if (TxtAltSagIstatistik != null)
                {
                    TxtAltSagIstatistik.Text = $"{_kameraGenislik}x{_kameraYukseklik} | R-FPS: {rFps} | C-FPS: {cFps} | UI: {renFps} | Atlanan: {dropDiff}";
                }
            };
        }

        // ============================================================
        // GERİ DÖN
        // ============================================================

        private async void BtnGeriDon_Click(
            object sender,
            RoutedEventArgs e)
        {
            try
            {
                durum = false;

                await KamerayiKapatAsync();

                ModSecimi anaPencere = new ModSecimi();
                anaPencere.Show();

                Close();
            }
            catch (Exception ex)
            {
                MessageBox.Show(
                    "Kamera kapatılırken hata oluştu:\n" + ex.Message,
                    "Hata",
                    MessageBoxButton.OK,
                    MessageBoxImage.Error);
            }
        }

        // ============================================================
        // EKRAN DURAKLAT
        // ============================================================

        private void Goruntu_MouseLeftButtonUp(
            object sender,
            System.Windows.Input.MouseButtonEventArgs e)
        {
            if (!durum)
                return;

            _isPaused = !_isPaused;

            if (_isPaused)
            {
                lock (_canliKareLock)
                {
                    if (_canliKareHub != null &&
                        !_canliKareHub.Empty() &&
                        !_canliKareHub.IsDisposed)
                    {
                        _dondurulmusKare ??= new Mat();
                        _canliKareHub.CopyTo(_dondurulmusKare);
                    }
                }

                duraklatmaRozeti.Visibility =
                    Visibility.Visible;
            }
            else
            {
                duraklatmaRozeti.Visibility =
                    Visibility.Hidden;
            }
        }

        // ============================================================
        // AKTİF KARE
        // ============================================================

        private Mat? GetAktifKare()
        {
            if (_isPaused)
            {
                lock (_canliKareLock)
                {
                    if (_dondurulmusKare == null || _dondurulmusKare.Empty() || _dondurulmusKare.IsDisposed)
                        return null;

                    var pauseClone = new Mat();
                    _dondurulmusKare.CopyTo(pauseClone);
                    return pauseClone;
                }
            }

            lock (_canliKareLock)
            {
                if (_canliKareHub == null || _canliKareHub.Empty() || _canliKareHub.IsDisposed)
                    return null;

                var liveClone = new Mat();
                _canliKareHub.CopyTo(liveClone);
                return liveClone;
            }
        }

        // ============================================================
        // GÖRÜNTÜ DÖNDÜR
        // ============================================================

        private void BtnDondur_Click(
            object sender,
            RoutedEventArgs e)
        {
            _dondurmeAcisi =
                (_dondurmeAcisi + 90) % 360;

            BtnDondur.Content =
                $"🔄 Görüntüyü Döndür ({_dondurmeAcisi}°)";
        }

        // ============================================================
        // KAMERA BAŞLAT / DURDUR
        // ============================================================

        private async void Btndurum_Click(
            object sender,
            RoutedEventArgs e)
        {
            try
            {
                Btndurum.IsEnabled = false;

                if (!durum)
                {
                    await KamerayiBaslatAsync();
                }
                else
                {
                    await KamerayiKapatAsync();
                }
            }
            catch (Exception ex)
            {
                durum = false;

                await KamerayiKapatAsync();

                Btndurum.Content = "Kamerayı Başlat";
                Btndurum.Background = RedBrush;

                MessageBox.Show(
                    "Bağlantı hatası:\n" + ex.Message,
                    "Kamera Hatası",
                    MessageBoxButton.OK,
                    MessageBoxImage.Error);
            }
            finally
            {
                Btndurum.IsEnabled = true;
            }
        }

        // ============================================================
        // KAMERA BAŞLAT
        // ============================================================

        private Task KamerayiBaslatAsync()
        {
            string kameraAdresi =
                TxtKameraAdi.Text.Trim();

            if (string.IsNullOrWhiteSpace(kameraAdresi))
            {
                MessageBox.Show(
                    "Kamera adresi boş olamaz.",
                    "Uyarı",
                    MessageBoxButton.OK,
                    MessageBoxImage.Warning);

                return Task.CompletedTask;
            }

            VideoCapture capture;

            // --------------------------------------------------------
            // WEB CAM
            // --------------------------------------------------------

            if (int.TryParse(
                    kameraAdresi,
                    out int kameraIndex))
            {
                capture =
                    new VideoCapture(kameraIndex);

                capture.Set(
                    VideoCaptureProperties.FrameWidth,
                    1920);

                capture.Set(
                    VideoCaptureProperties.FrameHeight,
                    1080);
            }

            // --------------------------------------------------------
            // RTSP / AĞ KAMERASI
            // --------------------------------------------------------

            else
            {
                capture = new VideoCapture(kameraAdresi, VideoCaptureAPIs.FFMPEG);

                if (!capture.IsOpened())
                {
                    capture.Dispose();
                    capture = new VideoCapture(kameraAdresi, VideoCaptureAPIs.ANY);
                }
            }

            capture.Set(
                VideoCaptureProperties.BufferSize,
                1);

            if (!capture.IsOpened())
            {
                capture.Dispose();

                MessageBox.Show(
                    "IP Kameraya / RTSP yayınına bağlanılamadı!",
                    "Bağlantı Hatası",
                    MessageBoxButton.OK,
                    MessageBoxImage.Warning);

                return Task.CompletedTask;
            }

            lock (_captureLock)
            {
                _capture = capture;
            }

            // --------------------------------------------------------
            // FPS & ÇÖZÜNÜRLÜK
            // --------------------------------------------------------

            double fps =
                capture.Get(
                    VideoCaptureProperties.Fps);

            if (double.IsNaN(fps) ||
                fps < 1 ||
                fps > 120)
            {
                fps = 30.0;
            }

            _captureFps = fps;

            int w = (int)capture.Get(VideoCaptureProperties.FrameWidth);
            int h = (int)capture.Get(VideoCaptureProperties.FrameHeight);
            if (w > 0 && h > 0)
            {
                _kameraGenislik = w;
                _kameraYukseklik = h;
            }
            else
            {
                _kameraGenislik = 1920;
                _kameraYukseklik = 1080;
            }

            lock (_latestLock)
            {
                _latestFrame?.Dispose();
                _latestFrame = new Mat();
                _spareFrame?.Dispose();
                _spareFrame = new Mat();
            }

            // Sayaçları sıfırla
            Interlocked.Exchange(ref _readerFrameCount, 0);
            Interlocked.Exchange(ref _consumerFrameCount, 0);
            Interlocked.Exchange(ref _renderFrameCount, 0);
            Interlocked.Exchange(ref _droppedFrameCount, 0);
            _prevReaderCount = 0;
            _prevConsumerCount = 0;
            _prevRenderCount = 0;
            _prevDroppedCount = 0;

            durum = true;
            butondami = false;
            _isPaused = false;
            Interlocked.Exchange(ref _wantFrame, 1);
            _frameReady.Reset();

            duraklatmaRozeti.Visibility =
                Visibility.Hidden;

            secenekler.Visibility =
                Visibility.Visible;

            kamerabekleme.Visibility =
                Visibility.Hidden;

            Btndurum.Content =
                "Kamerayı Durdur";

            Btndurum.Background =
                GreenBrush;

            // --------------------------------------------------------
            // CAMERA TOKEN & GÖREVLER
            // --------------------------------------------------------

            _cameraCts?.Dispose();
            _cameraCts = new CancellationTokenSource();
            CancellationToken token = _cameraCts.Token;

            // Okuyucu (Reader) Döngüsü: LongRunning ayrı OS iş parçacığında çalışır
            _readerTask = Task.Factory.StartNew(
                () => CaptureReaderLoop(token),
                token,
                TaskCreationOptions.LongRunning,
                TaskScheduler.Default);

            // Tüketici (Consumer) Döngüsü
            _consumerTask = Task.Run(
                () => VideoDongusu(token),
                token);

            _telemetryTimer?.Start();

            return Task.CompletedTask;
        }

        // ============================================================
        // CAPTURE READER DÖNGÜSÜ (Kilit Tutmadan Soketi Sürekli Boşaltır)
        // ============================================================

        private void CaptureReaderLoop(CancellationToken token)
        {
            var sw = new Stopwatch();
            var lastSuccessfulGrab = Stopwatch.StartNew();

            while (!token.IsCancellationRequested && durum)
            {
                VideoCapture? cap;
                lock (_captureLock)
                {
                    cap = _capture;
                }

                if (cap == null || !cap.IsOpened())
                {
                    if (token.WaitHandle.WaitOne(10)) break;
                    continue;
                }

                sw.Restart();
                bool grabbed = false;
                try
                {
                    // SIFIR KİLİT! RTSP / FFmpeg soketini hat hızında anında tahliye eder:
                    grabbed = cap.Grab();
                }
                catch
                {
                    grabbed = false;
                }
                sw.Stop();
                _lastGrabMs = sw.Elapsed.TotalMilliseconds;

                if (!grabbed)
                {
                    if (lastSuccessfulGrab.ElapsedMilliseconds > 3500)
                    {
                        Debug.WriteLine("[CaptureReader] 3.5 saniye boyunca kare alınamadı.");
                    }

                    if (token.WaitHandle.WaitOne(5)) break;
                    continue;
                }

                lastSuccessfulGrab.Restart();
                Interlocked.Increment(ref _readerFrameCount);

                // Consumer hazır mı?
                if (Interlocked.CompareExchange(ref _wantFrame, 0, 1) == 1)
                {
                    // Sadece tüketici talep ettiğinde decode yap
                    bool retrieved = false;
                    var spare = _spareFrame ??= new Mat();
                    try
                    {
                        retrieved = cap.Retrieve(spare) && !spare.Empty();
                    }
                    catch
                    {
                        retrieved = false;
                    }

                    if (retrieved)
                    {
                        lock (_latestLock)
                        {
                            var temp = _latestFrame;
                            _latestFrame = spare;
                            _spareFrame = temp ?? new Mat();
                        }

                        _frameReady.Set();
                    }
                }
                else
                {
                    // Consumer meşgulse decode atla; CPU/GPU rahatlar, tampon birikmez!
                    Interlocked.Increment(ref _droppedFrameCount);
                }
            }
        }

        // ============================================================
        // ANA VİDEO DÖNGÜSÜ (Consumer)
        // ============================================================

        private void VideoDongusu(CancellationToken token)
        {
            using var frame = new Mat();

            while (!token.IsCancellationRequested && durum && !butondami)
            {
                // Okuyucuya yeni kare istediğimizi ilet
                Interlocked.Exchange(ref _wantFrame, 1);

                // Yeni çözülmüş kare hazır olana kadar bekle (200ms timeout)
                if (!_frameReady.WaitOne(200))
                {
                    continue;
                }

                if (token.IsCancellationRequested || !durum)
                    break;

                lock (_latestLock)
                {
                    if (_latestFrame == null || _latestFrame.Empty())
                        continue;

                    _latestFrame.CopyTo(frame);
                }

                if (frame.Empty())
                    continue;

                Interlocked.Increment(ref _consumerFrameCount);

                // ----------------------------------------------------
                // DÖNDÜRME
                // ----------------------------------------------------
                switch (_dondurmeAcisi)
                {
                    case 90:
                        Cv2.Rotate(frame, frame, RotateFlags.Rotate90Clockwise);
                        break;
                    case 180:
                        Cv2.Rotate(frame, frame, RotateFlags.Rotate180);
                        break;
                    case 270:
                        Cv2.Rotate(frame, frame, RotateFlags.Rotate90Counterclockwise);
                        break;
                }

                // ====================================================
                // CANLI KARE HUB GÜNCELLEMESİ
                // Video döngüsünü ASLA bekletmez, temiz kareyi hub'a kopyalar.
                // ====================================================
                lock (_canliKareLock)
                {
                    _canliKareHub ??= new Mat();
                    frame.CopyTo(_canliKareHub);
                }

                // ====================================================
                // KAYIT
                // ====================================================
                if (kayit)
                {
                    KayitKuyrugunaFrameEkle(frame);
                }

                // ====================================================
                // AI ÇİZİMLERİ (HUD / Kutular)
                // ====================================================
                if (_canliAiAktif)
                {
                    try
                    {
                        // Motor sadece mevcut tespitlerin çizimini yapar (sıfır kilit, < 0.1ms)
                        _plakaMotoru.CizimleriUygula(frame);
                    }
                    catch
                    {
                    }
                }

                // ====================================================
                // UI
                // ====================================================
                if (!_isPaused)
                {
                    UpdateFrameDisplay(frame);
                }
            }
        }

        // ============================================================
        // AI WORKER DÖNGÜSÜ (Tamamen Bağımsız, Video Döngüsünü Bekletmez)
        // ============================================================

        private void AiWorkerDongusu(
            CancellationToken token)
        {
            using var islenecekKare =
                new Mat();

            const int hedefFps = 15;
            const int frameSureMs = 1000 / hedefFps;
            var sw = new Stopwatch();

            while (!token.IsCancellationRequested && _canliAiAktif)
            {
                sw.Restart();
                bool kareAlindi = false;

                lock (_canliKareLock)
                {
                    if (_canliKareHub != null &&
                        !_canliKareHub.Empty() &&
                        !_canliKareHub.IsDisposed)
                    {
                        _canliKareHub.CopyTo(islenecekKare);
                        kareAlindi = true;
                    }
                }

                if (!kareAlindi || islenecekKare.Empty())
                {
                    if (token.WaitHandle.WaitOne(15))
                        break;

                    continue;
                }

                try
                {
                    var tespitler =
                        _plakaMotoru.KareyiTara(
                            islenecekKare);

                    foreach (var arac in tespitler)
                    {
                        if (string.IsNullOrWhiteSpace(
                                arac.Plaka))
                        {
                            continue;
                        }

                        if (_okunanPlakalar.Add(
                                arac.Plaka))
                        {
                            Dispatcher.BeginInvoke(
                                new Action(() =>
                                {
                                    try
                                    {
                                        if (PlakaListesi == null)
                                            return;

                                        const int maxListe =
                                            500;

                                        if (PlakaListesi.Items.Count
                                            >= maxListe)
                                        {
                                            PlakaListesi.Items.RemoveAt(
                                                PlakaListesi.Items.Count - 1);
                                        }

                                        PlakaListesi.Items.Insert(
                                            0,
                                            arac.ToString());
                                    }
                                    catch
                                    {
                                    }
                                }),
                                DispatcherPriority.Background);
                        }
                    }
                }
                catch
                {
                    // AI hatası kamerayı düşürmesin.
                }

                sw.Stop();
                int kalanBekleme = (int)(frameSureMs - sw.ElapsedMilliseconds);
                if (kalanBekleme > 1)
                {
                    if (token.WaitHandle.WaitOne(kalanBekleme))
                        break;
                }
            }
        }

        // ============================================================
        // CANLI AI AÇ / KAPAT
        // ============================================================

        private async void BtnCanliAi_Click(
            object sender,
            RoutedEventArgs e)
        {
            if (!_canliAiAktif)
            {
                BaslatAi();
            }
            else
            {
                await DurdurAiAsync();
            }
        }


        private void BtnDroneKontrol_Click(
            object sender,
            RoutedEventArgs e)
        {
           DroneControlWindow window = new DroneControlWindow();
            window.Show();
           
        }

        // ============================================================
        // CANLI MESAFE ÖLÇER AÇ / KAPAT
        // ============================================================

        private void BtnMesafeOlcer_Click(
            object sender,
            RoutedEventArgs e)
        {
            _plakaMotoru.IsMesafeOlcerAktif = !_plakaMotoru.IsMesafeOlcerAktif;

            if (_plakaMotoru.IsMesafeOlcerAktif)
            {
                BtnMesafeOlcer.Background = RedBrush;
                BtnMesafeOlcer.Content = "⏹️ Mesafe Ölçer Durdur";
            }
            else
            {
                BtnMesafeOlcer.Background = CreateFrozenBrush("#0D9488");
                BtnMesafeOlcer.Content = "📏 Canlı Mesafe Ölçer Aç";
            }
        }

        private void BaslatAi()
        {
            lock (_aiLifecycleLock)
            {
                if (_aiTask != null &&
                    !_aiTask.IsCompleted)
                {
                    return;
                }

                _okunanPlakalar.Clear();

                _aiCts?.Dispose();

                _aiCts =
                    new CancellationTokenSource();

                CancellationToken token =
                    _aiCts.Token;

                _canliAiAktif = true;

                _aiTask =
                    Task.Run(
                        () => AiWorkerDongusu(token),
                        token);
            }

            BtnCanliAi.Background =
                GreenBrush;

            BtnCanliAi.Content =
                "⏹️ Canlı AI Takibi Durdur";
        }

        private async Task DurdurAiAsync()
        {
            Task? task;

            lock (_aiLifecycleLock)
            {
                _canliAiAktif = false;

                _aiCts?.Cancel();

                task = _aiTask;
            }

            if (task != null)
            {
                try
                {
                    await task;
                }
                catch
                {
                }
            }

            lock (_aiLifecycleLock)
            {
                _aiTask = null;

                _aiCts?.Dispose();
                _aiCts = null;
            }

            BtnCanliAi.Background =
                IndigoBrush;

            BtnCanliAi.Content =
                "🚀 Canlı AI Takip Başlat";
        }

        // ============================================================
        // FRAME RENDER
        // ============================================================

        private void UpdateFrameDisplay(
            Mat frame)
        {
            if (!durum ||
                frame == null ||
                frame.IsDisposed ||
                frame.Empty())
            {
                return;
            }

            try
            {
                int width = frame.Cols;
                int height = frame.Rows;

                int channels = frame.Channels();

                if (channels != 3)
                {
                    using var converted =
                        new Mat();

                    if (channels == 4)
                    {
                        Cv2.CvtColor(
                            frame,
                            converted,
                            ColorConversionCodes.BGRA2BGR);

                        UpdateFrameDisplayInternal(
                            converted);
                    }

                    return;
                }

                UpdateFrameDisplayInternal(frame);
            }
            catch
            {
            }
        }

        private void UpdateFrameDisplayInternal(
            Mat frame)
        {
            int width = frame.Cols;
            int height = frame.Rows;

            int stride = checked(
                (int)frame.Step());

            int bufferSize = checked(
                stride * height);

            if (bufferSize <= 0)
                return;

            lock (_renderLock)
            {
                EnsureRenderBuffers(bufferSize);

                byte[] backBuffer =
                    _frontBufferIndex == 0
                        ? _renderBufferB!
                        : _renderBufferA!;

                Marshal.Copy(
                    frame.Data,
                    backBuffer,
                    0,
                    bufferSize);

                _renderWidth = width;
                _renderHeight = height;
                _renderStride = stride;

                _frontBufferIndex =
                    _frontBufferIndex == 0
                        ? 1
                        : 0;

                Interlocked.Increment(
                    ref _renderVersion);
            }

            ScheduleRender();
        }

        // ============================================================
        // RENDER BUFFER OLUŞTUR
        // ============================================================

        private void EnsureRenderBuffers(
            int size)
        {
            if (_renderBufferA != null &&
                _renderBufferB != null &&
                _renderBufferA.Length == size &&
                _renderBufferB.Length == size)
            {
                return;
            }

            _renderBufferA =
                new byte[size];

            _renderBufferB =
                new byte[size];
        }

        // ============================================================
        // UI RENDER PLANLA
        // ============================================================

        private void ScheduleRender()
        {
            if (Dispatcher.HasShutdownStarted ||
                Dispatcher.HasShutdownFinished)
            {
                return;
            }

            if (Interlocked.Exchange(
                    ref _renderPending,
                    1) == 1)
            {
                return;
            }

            try
            {
                Dispatcher.BeginInvoke(
                    new Action(RenderLatestFrame),
                    DispatcherPriority.Render);
            }
            catch
            {
                Interlocked.Exchange(
                    ref _renderPending,
                    0);
            }
        }

        // ============================================================
        // EN SON FRAME'I UI'A YAZ
        // ============================================================

        private void RenderLatestFrame()
        {
            long versionRendered;

            try
            {
                if (!durum ||
                    Goruntu == null)
                {
                    return;
                }

                lock (_renderLock)
                {
                    if (_renderBufferA == null ||
                        _renderBufferB == null ||
                        _renderWidth <= 0 ||
                        _renderHeight <= 0)
                    {
                        return;
                    }

                    byte[] frontBuffer =
                        _frontBufferIndex == 0
                            ? _renderBufferA
                            : _renderBufferB;

                    if (_writeableBitmap == null ||
                        _writeableBitmap.PixelWidth !=
                            _renderWidth ||
                        _writeableBitmap.PixelHeight !=
                            _renderHeight)
                    {
                        _writeableBitmap =
                            new WriteableBitmap(
                                _renderWidth,
                                _renderHeight,
                                96,
                                96,
                                PixelFormats.Bgr24,
                                null);

                        Goruntu.Source =
                            _writeableBitmap;
                    }

                    versionRendered =
                        Interlocked.Read(
                            ref _renderVersion);

                    _writeableBitmap.WritePixels(
                        new Int32Rect(
                            0,
                            0,
                            _renderWidth,
                            _renderHeight),
                        frontBuffer,
                        _renderStride,
                        0);

                    Interlocked.Increment(ref _renderFrameCount);
                }
            }
            catch
            {
                versionRendered =
                    Interlocked.Read(
                        ref _renderVersion);
            }
            finally
            {
                Interlocked.Exchange(
                    ref _renderPending,
                    0);
            }

            // Render sırasında yeni frame geldiyse
            // tekrar UI update planla.
            if (versionRendered !=
                Interlocked.Read(
                    ref _renderVersion))
            {
                ScheduleRender();
            }
        }

        // ============================================================
        // VIDEO KAYDI BAŞLAT / DURDUR
        // ============================================================

        private async void BtnVideoKaydet_Click(
            object sender,
            RoutedEventArgs e)
        {
            try
            {
                if (!kayit)
                {
                    bool basladi =
                        BaslatVideoKaydi();

                    if (!basladi)
                        return;
                }
                else
                {
                    await DurdurVideoKaydiAsync();
                }
            }
            catch (Exception ex)
            {
                await DurdurVideoKaydiAsync();

                MessageBox.Show(
                    "Video kayıt işleminde hata:\n" +
                    ex.Message,
                    "Kayıt Hatası",
                    MessageBoxButton.OK,
                    MessageBoxImage.Error);
            }
        }

        private bool BaslatVideoKaydi()
        {
            SaveFileDialog dialog =
                new SaveFileDialog
                {
                    Title =
                        "Videonun Kaydedileceği Yeri ve İsmi Seçin",

                    Filter =
                        "MP4 Video (*.mp4)|*.mp4|" +
                        "AVI Video (*.avi)|*.avi|" +
                        "Tüm Dosyalar (*.*)|*.*",

                    DefaultExt = ".mp4",

                    FileName =
                        $"video_{DateTime.Now:yyyyMMdd_HHmmss}.mp4",

                    InitialDirectory =
                        Environment.GetFolderPath(
                            Environment.SpecialFolder.Desktop)
                };

            bool? sonuc =
                dialog.ShowDialog();

            if (sonuc != true)
                return false;

            if (!durum || _kameraGenislik <= 0 || _kameraYukseklik <= 0)
            {
                MessageBox.Show(
                    "Önce kamerayı başlatmalısın.",
                    "Uyarı",
                    MessageBoxButton.OK,
                    MessageBoxImage.Warning);

                return false;
            }

            int width = _kameraGenislik;
            int height = _kameraYukseklik;

            if (_dondurmeAcisi == 90 ||
                _dondurmeAcisi == 270)
            {
                (width, height) =
                    (height, width);
            }

            if (width <= 0 ||
                height <= 0)
            {
                MessageBox.Show(
                    "Kamera çözünürlüğü alınamadı.",
                    "Hata",
                    MessageBoxButton.OK,
                    MessageBoxImage.Error);

                return false;
            }

            VideoWriter writer =
                new VideoWriter(
                    dialog.FileName,
                    FourCC.FromString("mp4v"),
                    _captureFps,
                    new OpenCvSharp.Size(
                        width,
                        height));

            if (!writer.IsOpened())
            {
                writer.Dispose();

                MessageBox.Show(
                    "Video kodlayıcı başlatılamadı.",
                    "Kayıt Hatası",
                    MessageBoxButton.OK,
                    MessageBoxImage.Error);

                return false;
            }

            BlockingCollection<Mat> queue =
                new BlockingCollection<Mat>(
                    RecordingQueueCapacity);

            lock (_recordingLock)
            {
                _videoWriter =
                    writer;

                _recordingQueue =
                    queue;

                kayit = true;

                _recordingTask =
                    Task.Run(
                        () => VideoKayitWorker(
                            queue,
                            writer));
            }

            BtnVideoKaydet.Background =
                RedBrush;

            BtnVideoKaydet.Content =
                "⏹️ Kaydı Durdur";

            kamerakayit.Visibility =
                Visibility.Visible;

            return true;
        }

        // ============================================================
        // KAYIT KUYRUĞUNA FRAME EKLE
        // ============================================================

        private void KayitKuyrugunaFrameEkle(
            Mat frame)
        {
            BlockingCollection<Mat>? queue;

            lock (_recordingLock)
            {
                if (!kayit ||
                    _recordingQueue == null)
                {
                    return;
                }

                queue = _recordingQueue;
            }

            Mat kopya =
                new Mat();

            try
            {
                frame.CopyTo(kopya);

                if (queue.IsAddingCompleted)
                {
                    kopya.Dispose();
                    return;
                }

                if (queue.TryAdd(kopya))
                {
                    return;
                }

                // Queue doluysa en eski frame'i düşür.
                if (queue.TryTake(
                        out Mat? eskiFrame))
                {
                    eskiFrame.Dispose();
                }

                if (!queue.IsAddingCompleted &&
                    queue.TryAdd(kopya))
                {
                    return;
                }

                kopya.Dispose();
            }
            catch
            {
                kopya.Dispose();
            }
        }

        // ============================================================
        // KAYIT WORKER
        // ============================================================

        private void VideoKayitWorker(
            BlockingCollection<Mat> queue,
            VideoWriter writer)
        {
            try
            {
                foreach (Mat frame in
                         queue.GetConsumingEnumerable())
                {
                    try
                    {
                        writer.Write(frame);
                    }
                    catch
                    {
                        // Tek frame hatası kayıt worker'ını düşürmesin.
                    }
                    finally
                    {
                        frame.Dispose();
                    }
                }
            }
            finally
            {
                writer.Release();
                writer.Dispose();
            }
        }

        // ============================================================
        // KAYDI DURDUR
        // ============================================================

        private async Task DurdurVideoKaydiAsync()
        {
            Task? recordingTask = null;
            BlockingCollection<Mat>? queue = null;

            lock (_recordingLock)
            {
                if (!kayit &&
                    _recordingQueue == null)
                {
                    return;
                }

                kayit = false;

                queue =
                    _recordingQueue;

                recordingTask =
                    _recordingTask;

                _recordingQueue = null;
                _recordingTask = null;
                _videoWriter = null;

                if (queue != null &&
                    !queue.IsAddingCompleted)
                {
                    queue.CompleteAdding();
                }
            }

            if (recordingTask != null)
            {
                try
                {
                    await recordingTask;
                }
                catch
                {
                }
            }

            queue?.Dispose();

            BtnVideoKaydet.Background =
                PurpleBrush;

            BtnVideoKaydet.Content =
                "🎥 Video Kaydı Başlat";

            kamerakayit.Visibility =
                Visibility.Hidden;
        }

        // ============================================================
        // GEMINI
        // ============================================================

        private async void Btngeminisorgulat_Click(
            object sender,
            RoutedEventArgs e)
        {
            try
            {
                using Mat? anlikKare =
                    GetAktifKare();

                if (anlikKare == null ||
                    anlikKare.Empty())
                {
                    MessageBox.Show(
                        "Analiz edilecek görüntü bulunamadı.",
                        "Uyarı",
                        MessageBoxButton.OK,
                        MessageBoxImage.Warning);

                    return;
                }

                BtnGeminiyesorgulat.IsEnabled =
                    false;

                BtnGeminiyesorgulat.Background =
                    Brushes.Gray;

                BtnGeminiyesorgulat.Content =
                    "⏳ Sorgulanıyor...";

                string soru =
                    string.IsNullOrWhiteSpace(
                        TxtGeminiSoru.Text)
                        ? "Bu görselde ne görüyorsun? Detaylı açıkla."
                        : TxtGeminiSoru.Text.Trim();

                geminiPanel.Visibility =
                    Visibility.Visible;

                geminicevap.Text =
                    "Gemini yanıtı hazırlanıyor...";

                byte[] gorselData =
                    anlikKare.ToBytes(".jpg");

                string cevap =
                    await GeminiService.GetGeminiDataAsync(
                        gorselData,
                        soru);

                geminicevap.Text =
                    cevap;
            }
            catch (Exception ex)
            {
                MessageBox.Show(
                    "Gemini sorgusunda hata:\n" +
                    ex.Message,
                    "Gemini Hatası",
                    MessageBoxButton.OK,
                    MessageBoxImage.Error);
            }
            finally
            {
                BtnGeminiyesorgulat.IsEnabled =
                    true;

                BtnGeminiyesorgulat.Background =
                    AmberBrush;

                BtnGeminiyesorgulat.Content =
                    "🤖 Gemini'ye Sorgulat";
            }
        }

        // ============================================================
        // HD FOTOĞRAF
        // ============================================================

        private async void BtnHdFotoCek_Click(
            object sender,
            RoutedEventArgs e)
        {
            try
            {
                string projeAnaDizini =
                    Path.GetFullPath(
                        Path.Combine(
                            AppDomain.CurrentDomain.BaseDirectory,
                            @"..\..\..\"));

                string aiExeKonum =
                    @"ai_engine\upscayl-bin.exe";

                string aiExeYolu =
                    Path.Combine(
                        projeAnaDizini,
                        aiExeKonum);

                string? releaseAiExeYolu =
                    null;

                if (!File.Exists(aiExeYolu))
                {
                    string calisanRelease =
                        AppDomain.CurrentDomain.BaseDirectory;

                    releaseAiExeYolu =
                        Path.Combine(
                            calisanRelease,
                            @"ai_engine\upscayl-bin.exe");

                    if (!File.Exists(releaseAiExeYolu))
                    {
                        MessageBox.Show(
                            "Upscayl uygulaması bulunamadı.",
                            "Hata",
                            MessageBoxButton.OK,
                            MessageBoxImage.Error);

                        return;
                    }
                }

                using Mat? anlikKare =
                    GetAktifKare();

                if (anlikKare == null ||
                    anlikKare.Empty())
                {
                    MessageBox.Show(
                        "Kaydedilecek görüntü bulunamadı.",
                        "Uyarı",
                        MessageBoxButton.OK,
                        MessageBoxImage.Warning);

                    return;
                }

                await GorselKaydet(
                    anlikKare,
                    1);

                if (string.IsNullOrWhiteSpace(
                        secilenYolai))
                {
                    return;
                }

                string aiYolu =
                    releaseAiExeYolu ??
                    aiExeYolu;

                await aigorseluret(
                    secilenYolai,
                    aiYolu);
            }
            catch (Exception ex)
            {
                MessageBox.Show(
                    "HD fotoğraf işleminde hata:\n" +
                    ex.Message,
                    "Hata",
                    MessageBoxButton.OK,
                    MessageBoxImage.Error);
            }
        }

        // ============================================================
        // UPSCAYL
        // ============================================================

        private async Task aigorseluret(
            string islenecekGorselYolu,
            string secilenyolyazilim)
        {
            string? klasor =
                Path.GetDirectoryName(
                    islenecekGorselYolu);

            if (string.IsNullOrWhiteSpace(klasor))
                return;

            string cikisyolu =
                Path.Combine(
                    klasor,
                    $"hd_{Path.GetFileName(islenecekGorselYolu)}");

            string modelsYolu =
                Path.Combine(
                    Path.GetDirectoryName(
                        secilenyolyazilim) ?? "",
                    "models");

            const string modelAdi =
                "high-fidelity-4x";

            var startInfo =
                new ProcessStartInfo
                {
                    FileName =
                        secilenyolyazilim,

                    WorkingDirectory =
                        Path.GetDirectoryName(
                            secilenyolyazilim),

                    Arguments =
                        $"-i \"{islenecekGorselYolu}\" " +
                        $"-o \"{cikisyolu}\" " +
                        $"-m \"{modelsYolu}\" " +
                        $"-n {modelAdi} " +
                        "-s 4",

                    CreateNoWindow = true,

                    UseShellExecute = false,

                    RedirectStandardOutput = true,

                    RedirectStandardError = true
                };

            using Process? process =
                Process.Start(startInfo);

            if (process == null)
            {
                MessageBox.Show(
                    "Upscayl başlatılamadı.",
                    "Hata",
                    MessageBoxButton.OK,
                    MessageBoxImage.Error);

                return;
            }

            string output =
                await process.StandardOutput.ReadToEndAsync();

            string error =
                await process.StandardError.ReadToEndAsync();

            await process.WaitForExitAsync();

            if (process.ExitCode == 0 &&
                File.Exists(cikisyolu))
            {
                MessageBox.Show(
                    "Kalite iyileştirme tamamlandı!",
                    "Bilgi",
                    MessageBoxButton.OK,
                    MessageBoxImage.Information);
            }
            else
            {
                MessageBox.Show(
                    "Upscayl işlemi başarısız oldu.\n\n" +
                    $"Exit Code: {process.ExitCode}\n\n" +
                    error,
                    "AI İşlem Hatası",
                    MessageBoxButton.OK,
                    MessageBoxImage.Error);
            }

            secilenYolai =
                string.Empty;
        }

        // ============================================================
        // NORMAL FOTOĞRAF
        // ============================================================

        private async void btn_gorselkaydet(
            object sender,
            RoutedEventArgs e)
        {
            using Mat? anlikKare =
                GetAktifKare();

            if (anlikKare == null ||
                anlikKare.Empty())
            {
                MessageBox.Show(
                    "Kaydedilecek görüntü bulunamadı.",
                    "Uyarı",
                    MessageBoxButton.OK,
                    MessageBoxImage.Warning);

                return;
            }

            await GorselKaydet(
                anlikKare,
                0);
        }

        // ============================================================
        // GÖRSEL KAYDET
        // ============================================================

        private static async Task GorselKaydet(
            Mat mat,
            int durum)
        {
            SaveFileDialog dialog =
                new SaveFileDialog
                {
                    Title =
                        "Fotoğrafın Kaydedileceği Yeri ve İsmi Seçin",

                    Filter =
                        "JPEG Görseli (*.jpg)|*.jpg|" +
                        "PNG Görseli (*.png)|*.png|" +
                        "Tüm Dosyalar (*.*)|*.*",

                    DefaultExt = ".jpg",

                    FileName =
                        $"gorsel_{DateTime.Now:yyyyMMdd_HHmmss}.jpg",

                    InitialDirectory =
                        Environment.GetFolderPath(
                            Environment.SpecialFolder.Desktop)
                };

            bool? sonuc =
                dialog.ShowDialog();

            if (sonuc != true)
                return;

            string secilenYol =
                dialog.FileName;

            string uzanti =
                Path.GetExtension(
                    secilenYol)
                .ToLowerInvariant();

            string format =
                uzanti == ".png"
                    ? ".png"
                    : ".jpg";

            byte[] anlikFoto =
                mat.ToBytes(format);

            await File.WriteAllBytesAsync(
                secilenYol,
                anlikFoto);

            if (durum == 1)
            {
                secilenYolai =
                    secilenYol;

                MessageBox.Show(
                    "AI için görsel kaydedildi, işleme başlanıyor...",
                    "Bilgi",
                    MessageBoxButton.OK,
                    MessageBoxImage.Information);
            }
            else
            {
                MessageBox.Show(
                    "Fotoğraf başarıyla kaydedildi!",
                    "Bilgi",
                    MessageBoxButton.OK,
                    MessageBoxImage.Information);
            }
        }

        // ============================================================
        // KAMERA KAPAT
        // ============================================================

        private async Task KamerayiKapatAsync()
        {
            durum = false;
            butondami = true;
            _isPaused = false;

            _telemetryTimer?.Stop();

            // --------------------------------------------------------
            // 1) AI DURDUR
            // --------------------------------------------------------
            await DurdurAiAsync();

            // --------------------------------------------------------
            // 2) KAMERA TOKEN İPTAL & HANDLE TETİKLE
            // --------------------------------------------------------
            CancellationTokenSource? cts = _cameraCts;
            _cameraCts = null;

            if (cts != null)
            {
                try
                {
                    cts.Cancel();
                }
                catch
                {
                }
            }

            _frameReady.Set(); // Consumer döngüsünü beklemeden çıkar

            // --------------------------------------------------------
            // 3) READER VE CONSUMER TASK'LERİN BİTMESİNİ BEKLE
            // --------------------------------------------------------
            Task? readerTask = _readerTask;
            Task? consumerTask = _consumerTask;
            _readerTask = null;
            _consumerTask = null;

            if (readerTask != null)
            {
                try { await readerTask; } catch { }
            }

            if (consumerTask != null)
            {
                try { await consumerTask; } catch { }
            }

            cts?.Dispose();

            // --------------------------------------------------------
            // 4) KAYDI KAPAT
            // --------------------------------------------------------
            await DurdurVideoKaydiAsync();

            // --------------------------------------------------------
            // 5) CAPTURE DISPOSE (Thread'ler tamamen durduktan sonra!)
            // --------------------------------------------------------
            lock (_captureLock)
            {
                if (_capture != null)
                {
                    try
                    {
                        _capture.Release();
                    }
                    catch
                    {
                    }

                    try
                    {
                        _capture.Dispose();
                    }
                    catch
                    {
                    }

                    _capture = null;
                }

                kayit = false;
            }

            // --------------------------------------------------------
            // 6) BELLEK TEMİZLİĞİ (Latest, Spare, Hub, Dondurulmus)
            // --------------------------------------------------------
            lock (_latestLock)
            {
                _latestFrame?.Dispose();
                _latestFrame = null;
                _spareFrame?.Dispose();
                _spareFrame = null;
            }

            lock (_canliKareLock)
            {
                _canliKareHub?.Dispose();
                _canliKareHub = null;

                _dondurulmusKare?.Dispose();
                _dondurulmusKare = null;
            }

            // --------------------------------------------------------
            // 7) UI RESET
            // --------------------------------------------------------
            try
            {
                if (!Dispatcher.HasShutdownStarted &&
                    !Dispatcher.HasShutdownFinished)
                {
                    await Dispatcher.InvokeAsync(() =>
                    {
                        if (Goruntu != null)
                            Goruntu.Source = null;

                        if (duraklatmaRozeti != null)
                        {
                            duraklatmaRozeti.Visibility =
                                Visibility.Hidden;
                        }

                        _writeableBitmap = null;

                        if (Btndurum != null)
                        {
                            Btndurum.Content =
                                "Kamerayı Başlat";

                            Btndurum.Background =
                                RedBrush;
                        }

                        if (secenekler != null)
                        {
                            secenekler.Visibility =
                                Visibility.Hidden;
                        }

                        if (kamerabekleme != null)
                        {
                            kamerabekleme.Visibility =
                                Visibility.Visible;
                        }

                        if (TxtAltSolBilgi != null)
                            TxtAltSolBilgi.Text = "Canlı Önizleme Monitörü";

                        if (TxtAltSagIstatistik != null)
                            TxtAltSagIstatistik.Text = "1080p | AI Aktif";
                    });
                }
            }
            catch
            {
            }

            // --------------------------------------------------------
            // 8) RENDER BUFFER TEMİZLE
            // --------------------------------------------------------
            lock (_renderLock)
            {
                _renderBufferA = null;
                _renderBufferB = null;

                _renderWidth = 0;
                _renderHeight = 0;
                _renderStride = 0;

                Interlocked.Exchange(
                    ref _renderPending,
                    0);

                Interlocked.Exchange(
                    ref _renderVersion,
                    0);
            }

            butondami = false;
        }

        // ============================================================
        // WINDOW CLOSED
        // ============================================================

        protected override void OnClosed(
            EventArgs e)
        {
            try
            {
                durum = false;
                butondami = true;

                _telemetryTimer?.Stop();

                _cameraCts?.Cancel();
                _aiCts?.Cancel();
                _frameReady.Set();

                lock (_captureLock)
                {
                    try
                    {
                        _capture?.Release();
                    }
                    catch
                    {
                    }

                    try
                    {
                        _capture?.Dispose();
                    }
                    catch
                    {
                    }

                    _capture = null;
                }

                lock (_latestLock)
                {
                    _latestFrame?.Dispose();
                    _latestFrame = null;
                    _spareFrame?.Dispose();
                    _spareFrame = null;
                }

                lock (_recordingLock)
                {
                    try
                    {
                        if (_recordingQueue != null &&
                            !_recordingQueue.IsAddingCompleted)
                        {
                            _recordingQueue.CompleteAdding();
                        }
                    }
                    catch
                    {
                    }

                    _recordingQueue = null;
                    _videoWriter = null;
                    kayit = false;
                }

                lock (_canliKareLock)
                {
                    try
                    {
                        _canliKareHub?.Dispose();
                    }
                    catch
                    {
                    }

                    _canliKareHub = null;

                    try
                    {
                        _dondurulmusKare?.Dispose();
                    }
                    catch
                    {
                    }

                    _dondurulmusKare = null;
                }

                try
                {
                    _plakaMotoru.Dispose();
                }
                catch
                {
                }

                try
                {
                    _cameraCts?.Dispose();
                    _cameraCts = null;
                }
                catch
                {
                }

                try
                {
                    _aiCts?.Dispose();
                    _aiCts = null;
                }
                catch
                {
                }
            }
            catch
            {
            }

            base.OnClosed(e);
        }


        private void Btnharita_Click(object sender, RoutedEventArgs e)
        {
            DroneMap window = new DroneMap();
            window.Show();
        }

        private void BtnDronerf_Click(object a, RoutedEventArgs e)
        {
            rfcontroller window = new rfcontroller();
            window.Show();

        }

        private void BtnNasil_Click(object sender, RoutedEventArgs e)
        {
            string rehber =
        "📹 CANLI YAYIN VE KAMERA REHBERİ\n\n" +
        "1️⃣ OBS STUDIO İLE YAYIN AÇMA:\n" +
        "• OBS -> Ayarlar -> Yayın sekmesine gidin.\n" +
        "• Hizmet: 'Özel...' (Custom) seçin.\n" +
        "• Sunucu: rtsp://domainadresiniz.com:8554/live/kamera (veya kendi MediaMTX sunucunuzu) yazın.\n" +
        "• OBS'ten 'Yayını Başlat'a basın.\n" +
        "• Bu uygulamada kutucuğa aynı adresi yazıp 'Kamerayı Başlat' deyin.\n\n" +
        "2️⃣ WEBCAM İLE KULLANIM:\n" +
        "• Kutuya sadece '0' (ikinci kamera için '1') yazarak yerel kameranızı başlatabilirsiniz.\n\n" +
        "3️⃣ EK ÖZELLİKLER:\n" +
        "• Yayını Dondurma: Ekrana tıklayarak görüntüyü dondurabilir veya canlıya dönebilirsiniz.\n" +
        "• 🤖 Gemini AI: Kutucuğa soru yazıp o anki kareyi yapay zekaya analiz ettirebilirsiniz.\n" +
        "• ✨ HD Fotoğraf: Yapay zeka ile görüntüyü 4x netleştirebilirsiniz.\n" +
        "• 🎥 Kayıt: 'Video Kaydı Başlat' ile yayını MP4 olarak kaydedebilirsiniz.";

            MessageBox.Show(rehber, "Nasıl Kullanılır? - Kullanım Rehberi", MessageBoxButton.OK, MessageBoxImage.Information);
        }
    }
}