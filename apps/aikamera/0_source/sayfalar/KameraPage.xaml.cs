using aikamera.motorlar;
using Microsoft.Win32;
using OpenCvSharp;
using System;
using System.Diagnostics;
using System.IO;
using System.Runtime.InteropServices;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace aikamera
{
    public partial class KameraWindow : System.Windows.Window
    {
        // Statik ve Donmuş Fırçalar (Sıfır Bellek Tahsisi)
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

        public bool kayit = false;
        private bool durum = false;
        private VideoCapture? _capture;
        private int _dondurmeAcisi = 0;
        public static bool butondami = false;
        private VideoWriter? _videoWriter;
        public static int gemini = 0;

        public static string secilenYolai = string.Empty;

        private readonly object _captureLock = new object();
        private volatile bool _isRendering = false;
        private volatile bool _isPaused = false;
        private volatile bool _suppressProfileEvent = false;

        private byte[]? _frameBuffer;
        private WriteableBitmap? _writeableBitmap;
        private Mat? _sonBasariliKare;
        private Mat? _dondurulmusKare;

        public KameraWindow()
        {
            // 1. FFmpeg Ağ Akış Optimizasyonu (Takılma ve gecikmeyi önler)
            Environment.SetEnvironmentVariable("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rtsp_transport;tcp|fflags;nobuffer|max_delay;500000");

            InitializeComponent();
            secenekler.Visibility = Visibility.Hidden;

            InitializeConnectionProfileSelector();
            ConnectionProfileManager.ActiveProfileChanged += OnActiveProfileChanged;
        }

        private void InitializeConnectionProfileSelector()
        {
            _suppressProfileEvent = true;
            try
            {
                if (CmbConnectionProfile != null)
                {
                    CmbConnectionProfile.ItemsSource = ConnectionProfileManager.Profiles;
                    var active = ConnectionProfileManager.ActiveProfile;
                    CmbConnectionProfile.SelectedItem = active;
                    TxtKameraAdi.Text = active.VideoUrl;
                }
            }
            finally
            {
                _suppressProfileEvent = false;
            }
        }

        private void OnActiveProfileChanged(ConnectionProfile profile)
        {
            Dispatcher.Invoke(() =>
            {
                _suppressProfileEvent = true;
                try
                {
                    if (CmbConnectionProfile != null)
                    {
                        CmbConnectionProfile.SelectedItem = profile;
                    }
                    if (!durum)
                    {
                        TxtKameraAdi.Text = profile.VideoUrl;
                    }
                }
                finally
                {
                    _suppressProfileEvent = false;
                }
            });
        }

        private void CmbConnectionProfile_SelectionChanged(object sender, System.Windows.Controls.SelectionChangedEventArgs e)
        {
            if (_suppressProfileEvent) return;
            if (CmbConnectionProfile?.SelectedItem is ConnectionProfile selected)
            {
                ConnectionProfileManager.SelectProfile(selected.Kind);
            }
        }

        private void BtnGeriDon_Click(object sender, RoutedEventArgs e)
        {
            durum = false;
            KamerayiKapat();

            ModSecimi anaPencere = new ModSecimi();
            anaPencere.Show();
            this.Close();
        }

        // Ekrana tıklandığında yayını dondur veya canlıya dön (YouTube Canlı Yayın mantığı)
        private void Goruntu_MouseLeftButtonUp(object sender, System.Windows.Input.MouseButtonEventArgs e)
        {
            if (!durum) return;

            _isPaused = !_isPaused;

            if (_isPaused)
            {
                // 1. O anki kareyi dondurup Gemini/HD/Kaydet işlemleri için kilitliyoruz
                lock (_captureLock)
                {
                    if (_sonBasariliKare != null && !_sonBasariliKare.Empty())
                    {
                        if (_dondurulmusKare == null) _dondurulmusKare = new Mat();
                        _sonBasariliKare.CopyTo(_dondurulmusKare);
                    }
                }
                duraklatmaRozeti.Visibility = Visibility.Visible;
            }
            else
            {
                // 2. Canlı yayına anında geri dön
                duraklatmaRozeti.Visibility = Visibility.Hidden;
            }
        }

        // Duraklatılmışsa donan kareyi, canlıysa anlık kareyi getiren yardımcı
        private Mat? GetAktifKare()
        {
            lock (_captureLock)
            {
                var mat = new Mat();
                Mat? kaynak = _isPaused ? _dondurulmusKare : _sonBasariliKare;
                if (kaynak != null && !kaynak.Empty())
                {
                    kaynak.CopyTo(mat);
                    return mat;
                }
                return null;
            }
        }

        private void BtnDondur_Click(object sender, RoutedEventArgs e)
        {
            _dondurmeAcisi = (_dondurmeAcisi + 90) % 360;
            BtnDondur.Content = $"🔄 Görüntüyü Döndür ({_dondurmeAcisi}°)";
        }

        private void Btndurum_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                durum = !durum;

                if (durum)
                {
                    string vdsCanliYayin = TxtKameraAdi.Text.Trim();

                    // WebCam mi yoksa Ağ URL'si mi kontrolü
                    if (int.TryParse(vdsCanliYayin, out int kameraIndex))
                    {
                        _capture = new VideoCapture(kameraIndex);
                        _capture.Set(VideoCaptureProperties.FrameWidth, 1920);
                        _capture.Set(VideoCaptureProperties.FrameHeight, 1080);
                    }
                    else
                    {
                        // MediaMTX RTSP Sıfır-Gecikme & 'Reader too slow' Önleme Bayrakları (TCP + NoBuffer + LowDelay)
                        Environment.SetEnvironmentVariable("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rtsp_transport;tcp|max_delay;500000|reorder_queue_size;0|buffer_size;20480000|fflags;nobuffer|flags;low_delay|probesize;32|analyzeduration;0");
                        _capture = new VideoCapture(vdsCanliYayin, VideoCaptureAPIs.FFMPEG);
                    }

                    _capture.Set(VideoCaptureProperties.BufferSize, 1);

                    if (!_capture.IsOpened())
                    {
                        MessageBox.Show("IP Kameraya / Yayına bağlanılamadı!", "Bağlantı Hatası", MessageBoxButton.OK, MessageBoxImage.Warning);
                        durum = false;
                        return;
                    }

                    Btndurum.Content = "Kamerayı Durdur";
                    secenekler.Visibility = Visibility.Visible;
                    kamerabekleme.Visibility = Visibility.Hidden;
                    duraklatmaRozeti.Visibility = Visibility.Hidden;
                    _isPaused = false;
                    Btndurum.Background = GreenBrush;

                    butondami = false;
                    _ = Task.Run(() => VideoDongusu());
                }
                else
                {
                    Btndurum.Content = "Kamerayı Başlat";
                    secenekler.Visibility = Visibility.Hidden;
                    kamerabekleme.Visibility = Visibility.Visible;
                    duraklatmaRozeti.Visibility = Visibility.Hidden;
                    _isPaused = false;
                    Btndurum.Background = RedBrush;

                    KamerayiKapat();
                }
            }
            catch (Exception ex)
            {
                MessageBox.Show("Bağlantı hatası: " + ex.Message);
                durum = false;
                KamerayiKapat();
                Btndurum.Content = "Kamerayı Başlat";
                Btndurum.Background = RedBrush;
            }
            finally
            {
                Btndurum.IsEnabled = true;
            }
        }

        private void VideoDongusu()
        {
            try
            {
                using var frame = new Mat();

                while (durum && !butondami)
                {
                    bool kareGeldi = false;

                    try
                    {
                        lock (_captureLock)
                        {
                            if (_capture != null && _capture.IsOpened())
                            {
                                kareGeldi = _capture.Read(frame) && !frame.Empty();

                                if (kareGeldi)
                                {
                                    // 1. Döndürme
                                    if (_dondurmeAcisi == 90)
                                        Cv2.Rotate(frame, frame, RotateFlags.Rotate90Clockwise);
                                    else if (_dondurmeAcisi == 180)
                                        Cv2.Rotate(frame, frame, RotateFlags.Rotate180);
                                    else if (_dondurmeAcisi == 270)
                                        Cv2.Rotate(frame, frame, RotateFlags.Rotate90Counterclockwise);

                                    // 2. Video Kaydı
                                    if (kayit && _videoWriter != null && _videoWriter.IsOpened())
                                    {
                                        _videoWriter.Write(frame);
                                    }

                                    // 3. Son kare kopyası
                                    if (_sonBasariliKare == null)
                                        _sonBasariliKare = new Mat();
                                    frame.CopyTo(_sonBasariliKare);
                                }
                            }
                        }
                    }
                    catch (Exception)
                    {
                        kareGeldi = false;
                    }

                    if (!kareGeldi)
                    {
                        Thread.Sleep(5);
                        continue;
                    }

                    // Ekrana kesintisiz asenkron basma (Duraklatılmamışsa)
                    if (!_isPaused)
                    {
                        try
                        {
                            UpdateFrameDisplay(frame);
                        }
                        catch (Exception) { }
                    }
                }
            }
            finally
            {
            }
        }

        // Asenkron, İplik Güvenli ve Çamurlanmasız Ekrana Basma
        private void UpdateFrameDisplay(Mat frame)
        {
            if (!durum || frame == null || frame.IsDisposed || frame.Empty())
                return;

            if (_isRendering)
                return;

            try
            {
                // Yeşil Çizgi / Yırtılmayı Önleme: OpenCV belleğini %100 kesintisiz (Continuous) hale getir
                using var displayMat = frame.Clone();

                int genislik = displayMat.Cols;
                int yukseklik = displayMat.Rows;
                int satirAdimi = (int)displayMat.Step();
                int arabellekBoyutu = satirAdimi * yukseklik;

                if (arabellekBoyutu <= 0) return;

                if (_frameBuffer == null || _frameBuffer.Length != arabellekBoyutu)
                {
                    _frameBuffer = new byte[arabellekBoyutu];
                }

                Marshal.Copy(displayMat.Data, _frameBuffer, 0, arabellekBoyutu);

                if (Dispatcher.HasShutdownStarted) return;

                _isRendering = true;

                Dispatcher.BeginInvoke(new Action(() =>
                {
                    try
                    {
                        if (!durum || Goruntu == null || _frameBuffer == null) return;

                        if (_writeableBitmap == null || _writeableBitmap.PixelWidth != genislik || _writeableBitmap.PixelHeight != yukseklik)
                        {
                            _writeableBitmap = new WriteableBitmap(genislik, yukseklik, 96, 96, PixelFormats.Bgr24, null);
                            Goruntu.Source = _writeableBitmap;
                        }

                        _writeableBitmap.WritePixels(new Int32Rect(0, 0, genislik, yukseklik), _frameBuffer, satirAdimi, 0);
                    }
                    catch (Exception) { }
                    finally
                    {
                        _isRendering = false;
                    }
                }));
            }
            catch (Exception)
            {
                _isRendering = false;
            }
        }

        private void BtnVideoKaydet_Click(object sender, RoutedEventArgs e)
        {
            kayit = !kayit;

            if (kayit)
            {
                SaveFileDialog kaydetPenceresi = new SaveFileDialog
                {
                    Title = "Videonun Kaydedileceği Yeri ve İsmi Seçin",
                    Filter = "MP4 Video (*.mp4)|*.mp4|AVI Video (*.avi)|*.avi|Tüm Dosyalar (*.*)|*.*",
                    DefaultExt = ".mp4",
                    FileName = $"video_{DateTime.Now:yyyyMMdd_HHmmss}.mp4",
                    InitialDirectory = Environment.GetFolderPath(Environment.SpecialFolder.Desktop)
                };

                bool? sonuc = kaydetPenceresi.ShowDialog();
                bool baslatildi = false;

                if (sonuc == true)
                {
                    lock (_captureLock)
                    {
                        if (_capture != null && _capture.IsOpened())
                        {
                            string secilenVideoYolu = kaydetPenceresi.FileName;
                            int genislik = _capture.FrameWidth;
                            int yukseklik = _capture.FrameHeight;

                            if (_dondurmeAcisi == 90 || _dondurmeAcisi == 270)
                            {
                                int gecici = genislik;
                                genislik = yukseklik;
                                yukseklik = gecici;
                            }

                            _videoWriter = new VideoWriter(
                                secilenVideoYolu,
                                FourCC.FromString("mp4v"),
                                30.0,
                                new OpenCvSharp.Size(genislik, yukseklik)
                            );

                            baslatildi = true;
                        }
                    }
                }

                if (baslatildi)
                {
                    BtnVideoKaydet.Background = RedBrush;
                    BtnVideoKaydet.Content = "⏹️ Kaydı Durdur";
                    kamerakayit.Visibility = Visibility.Visible;
                }
                else
                {
                    kayit = false;
                }
            }
            else
            {
                lock (_captureLock)
                {
                    if (_videoWriter != null)
                    {
                        _videoWriter.Release();
                        _videoWriter.Dispose();
                        _videoWriter = null;
                    }
                }

                BtnVideoKaydet.Background = PurpleBrush;
                BtnVideoKaydet.Content = "🎥 Video Kaydı Başlat";
                kamerakayit.Visibility = Visibility.Hidden;

                MessageBox.Show("Video başarıyla kaydedildi!", "Bilgi", MessageBoxButton.OK, MessageBoxImage.Information);
            }
        }

        // Anında, beklemesiz Gemini Sorgulama
        private async void Btngeminisorgulat_Click(object sender, RoutedEventArgs e)
        {
            gemini = gemini + 1;
            if(gemini <= 5)
            {
                MessageBox.Show($"DEMO Kullanım { 5 - gemini} Hakkınız kaldı");

                try
                {
                    using var anlikKare = GetAktifKare();

                    if (anlikKare != null && !anlikKare.Empty())
                    {
                        byte[] gorselData = anlikKare.ToBytes(".jpg");
                        BtnGeminiyesorgulat.Background = Brushes.Gray;
                        BtnGeminiyesorgulat.Content = "⏳ Sorgulanıyor...";

                        string soru = string.IsNullOrWhiteSpace(TxtGeminiSoru.Text)
                            ? "Bu görselde ne görüyorsun? Detaylı açıkla."
                            : TxtGeminiSoru.Text.Trim();

                        geminiPanel.Visibility = Visibility.Visible;
                        geminicevap.Text = "Gemini yanıtı hazırlanıyor...";

                        string geminiCevabi = await GeminiService.GetGeminiDataAsync(gorselData, soru);
                        BtnGeminiyesorgulat.Background = AmberBrush;
                        BtnGeminiyesorgulat.Content = "🤖 Gemini'ye Sorgulat";
                        geminicevap.Text = geminiCevabi;
                    }
                }
                catch (Exception ex)
                {
                    BtnGeminiyesorgulat.Background = AmberBrush;
                    BtnGeminiyesorgulat.Content = "🤖 Gemini'ye Sorgulat";
                    MessageBox.Show("Gemini sorgusunda hata: " + ex.Message);
                }
            }
            else
            {
                MessageBox.Show("Kullanım Hakkın Kalmadı!");
            }

        }
            

        // Anında HD Fotoğraf
        private async void BtnHdFotoCek_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                string aiexeyolu = PlakaTespitMotoru.ResolvePath(
                    AppDomain.CurrentDomain.BaseDirectory,
                    @"ai_engine\upscayl-bin.exe");
                string? releaseaiexeyolu = null;

                if (!File.Exists(aiexeyolu))
                {
                    MessageBox.Show("Upscayl uygulaması bulunamadı.", "Hata", MessageBoxButton.OK, MessageBoxImage.Error);
                    return;
                }

                using var anlikKare = GetAktifKare();

                if (anlikKare != null && !anlikKare.Empty())
                {
                    await GorselKaydet(anlikKare, 1);
                    string sonyol = releaseaiexeyolu ?? aiexeyolu;
                    await aigorseluret(secilenYolai, sonyol);
                }
            }
            catch (Exception ex)
            {
                MessageBox.Show("İşlem hatası: " + ex.Message);
            }
        }

        private async Task aigorseluret(string islenecekGorselYolu, string secilenyolyazilim)
        {
            string cikisyolu = Path.Combine(Path.GetDirectoryName(islenecekGorselYolu) ?? "", $"hd_{Path.GetFileName(islenecekGorselYolu)}");
            string modelsYolu = Path.Combine(Path.GetDirectoryName(secilenyolyazilim) ?? "", "models");
            string modelAdi = "high-fidelity-4x";

            var startInfo = new ProcessStartInfo
            {
                FileName = secilenyolyazilim,
                WorkingDirectory = Path.GetDirectoryName(secilenyolyazilim),
                Arguments = $"-i \"{islenecekGorselYolu}\" -o \"{cikisyolu}\" -m \"{modelsYolu}\" -n {modelAdi} -s 4",
                CreateNoWindow = true,
                UseShellExecute = false
            };

            using var process = Process.Start(startInfo);
            if (process != null)
            {
                await process.WaitForExitAsync();
                MessageBox.Show("Kalite iyileştirme tamamlandı!", "Bilgi", MessageBoxButton.OK, MessageBoxImage.Information);
                secilenYolai = string.Empty;
            }
        }

        private async void btn_gorselkaydet(object sender, RoutedEventArgs e)
        {
            using var anlikKare = GetAktifKare();

            if (anlikKare != null && !anlikKare.Empty())
            {
                await GorselKaydet(anlikKare, 0);
            }
        }

        private static async Task GorselKaydet(Mat mat, int durum)
        {
            SaveFileDialog kaydetPenceresi = new SaveFileDialog
            {
                Title = "Fotoğrafın Kaydedileceği Yeri ve İsmi Seçin",
                Filter = "JPEG Görseli (*.jpg)|*.jpg|PNG Görseli (*.png)|*.png|Tüm Dosyalar (*.*)|*.*",
                DefaultExt = ".jpg",
                FileName = $"gorsel_{DateTime.Now:yyyyMMdd_HHmmss}.jpg",
                InitialDirectory = Environment.GetFolderPath(Environment.SpecialFolder.Desktop)
            };

            bool? sonuc = kaydetPenceresi.ShowDialog();
            if (sonuc == true)
            {
                string secilenYol = kaydetPenceresi.FileName;
                string uzanti = Path.GetExtension(secilenYol).ToLower();
                byte[] anlikfoto = mat.ToBytes(uzanti == ".png" ? ".png" : ".jpg");
                await File.WriteAllBytesAsync(secilenYol, anlikfoto);

                if (durum == 1)
                {
                    secilenYolai = secilenYol;
                    MessageBox.Show("AI için görsel kaydedildi, işleme başlanıyor...", "Bilgi", MessageBoxButton.OK, MessageBoxImage.Information);
                }
                else
                {
                    MessageBox.Show("Fotoğraf başarıyla kaydedildi!", "Bilgi", MessageBoxButton.OK, MessageBoxImage.Information);
                }
            }
        }

        private void KamerayiKapat()
        {
            durum = false;
            _isPaused = false;

            lock (_captureLock)
            {
                if (_capture != null)
                {
                    _capture.Release();
                    _capture.Dispose();
                    _capture = null;
                }

                if (_videoWriter != null)
                {
                    _videoWriter.Release();
                    _videoWriter.Dispose();
                    _videoWriter = null;
                }

                if (_sonBasariliKare != null)
                {
                    _sonBasariliKare.Dispose();
                    _sonBasariliKare = null;
                }

                if (_dondurulmusKare != null)
                {
                    _dondurulmusKare.Dispose();
                    _dondurulmusKare = null;
                }

                kayit = false;
            }

            try
            {
                if (!Dispatcher.HasShutdownStarted)
                {
                    Dispatcher.Invoke(() =>
                    {
                        if (Goruntu != null)
                            Goruntu.Source = null;
                        if (duraklatmaRozeti != null)
                            duraklatmaRozeti.Visibility = Visibility.Hidden;
                        _writeableBitmap = null;
                    });
                }
            }
            catch (Exception) { }

            _frameBuffer = null;
        }

        protected override void OnClosed(EventArgs e)
        {
            ConnectionProfileManager.ActiveProfileChanged -= OnActiveProfileChanged;
            durum = false;
            KamerayiKapat();
            base.OnClosed(e);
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