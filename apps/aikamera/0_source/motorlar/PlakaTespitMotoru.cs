using Microsoft.ML.OnnxRuntime;
using Microsoft.ML.OnnxRuntime.Tensors;
using OpenCvSharp;
using OpenCvSharp.Dnn;
using System;
using System.Buffers;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using System.Text.RegularExpressions;
using Tesseract;
using Windows.Graphics.Imaging;
using Windows.Media.Ocr;
using Windows.Storage.Streams;

using Rect = OpenCvSharp.Rect;
using Point = OpenCvSharp.Point;
using Size = OpenCvSharp.Size;

namespace aikamera.motorlar
{
    public sealed class TakipEdilenPlaka
    {
        public long Id { get; set; }
        public string Plaka { get; set; } = string.Empty;
        public string AracTuru { get; set; } = "Araç";
        public Rect Konum { get; set; }
        public Rect? PlakaKutusu { get; set; }
        public int KayipKareSayisi { get; set; }
        public DateTime IlkGorulme { get; set; } = DateTime.UtcNow;
        public DateTime SonGorulme { get; set; } = DateTime.UtcNow;
        public Dictionary<string, int> OkumaOylari { get; } = new();
        public int ToplamOkumaSayisi { get; set; }
        public bool PlakaKesinlesti { get; set; }
        public DateTime SonOcrZamani { get; set; } = DateTime.MinValue;
        public Point[]? PlakaKoseNoktalari { get; set; }
    }

    public sealed class RenderTrackItem
    {
        public Rect Konum { get; init; }
        public string AracTuru { get; init; } = "Araç";
        public Rect? PlakaKutusu { get; init; }
        public Point[]? PlakaKoseNoktalari { get; init; }
        public string PlakaMetni { get; init; } = string.Empty;
    }

    /// <summary>
    /// YOLOv8 araç + YOLOv8 plaka + Windows OCR + Tesseract ALPR motoru.
    /// Ağır inference/OCR işlemleri track lock'u dışında çalışır.
    /// </summary>
    public sealed class PlakaTespitMotoru : IDisposable
    {
        private const int ModelSize = 640;
        private const float VehicleConfidence = 0.38f;
        private const float VehicleNms = 0.45f;
        private const float PlateConfidence = 0.30f;
        private const float PlateNms = 0.40f;
        private const int VotingCount = 50;
        private const double MinimumVotingRatio = 0.35;
        private const int MaxMissingFrames = 20;
        private const double MatchDistance = 180.0;
        private const double MatchDistanceSquared = MatchDistance * MatchDistance;
        private const double MinimumIoU = 0.05;
        private const int OcrIntervalMs = 15;

        private InferenceSession? _vehicleSession;
        private string _vehicleInputName = "images";
        private readonly float[] _vehicleInputBuffer = new float[1 * 3 * ModelSize * ModelSize];

        private InferenceSession? _plateSession;
        private string _plateInputName = "images";
        private readonly float[] _plateInputBuffer = new float[1 * 3 * ModelSize * ModelSize];

        private TesseractEngine? _tesseractEngine;
        private OcrEngine? _winOcrEngine;

        private readonly List<TakipEdilenPlaka> _aktifTakipler = new();
        private readonly object _lock = new();
        private bool _disposed;
        private long _nextTrackId;

        // Windows OCR için tek AI worker çalıştığından yeniden kullanılabilir buffer yeterlidir.

        public bool IsYoloReady => _vehicleSession != null;
        public bool IsPlateNetReady => _plateSession != null;
        public bool IsOcrReady { get; private set; }
        public bool IsWinOcrReady => _winOcrEngine != null;
        public bool IsUsingGpu { get; private set; }
        public bool IsUsingCuda => IsUsingGpu;
        public string GpuInfo { get; private set; } = "CPU";

        private volatile RenderTrackItem[] _renderTracks = Array.Empty<RenderTrackItem>();
        public double SonInferenceSuresiMs { get; private set; }

        private static readonly Dictionary<int, string> AracSiniflari = new()
        {
            { 2, "Otomobil" },
            { 3, "Motosiklet" },
            { 5, "Otobus" },
            { 7, "Kamyon" }
        };

        private readonly struct VehicleDetection
        {
            public VehicleDetection(Rect box, string type, float confidence)
            {
                Box = box;
                Type = type;
                Confidence = confidence;
            }

            public Rect Box { get; }
            public string Type { get; }
            public float Confidence { get; }
        }

        private readonly struct TrackSnapshot
        {
            public TrackSnapshot(long id, Rect box, string type, int reads, bool locked, DateTime lastOcr, Rect? plateBox, Point center)
            {
                Id = id;
                Box = box;
                Type = type;
                Reads = reads;
                Locked = locked;
                LastOcr = lastOcr;
                PlateBox = plateBox;
                Center = center;
            }

            public long Id { get; }
            public Rect Box { get; }
            public string Type { get; }
            public int Reads { get; }
            public bool Locked { get; }
            public DateTime LastOcr { get; }
            public Rect? PlateBox { get; }
            public Point Center { get; }
        }

        private sealed class TrackOcrResult
        {
            public long TrackId { get; init; }
            public Rect VehicleBox { get; init; }
            public Rect? PlateBox { get; init; }
            public Point[]? PlateCorners { get; init; }
            public string Text { get; init; } = string.Empty;
        }

        public PlakaTespitMotoru()
        {
            string baseDir = AppDomain.CurrentDomain.BaseDirectory;

            LoadVehicleModel(baseDir);
            LoadPlateModel(baseDir);
            LoadWindowsOcr();
            LoadTesseract(baseDir);
        }

        private void LoadVehicleModel(string baseDir)
        {
            try
            {
                string path = ResolvePath(
                    baseDir,
                    @"ai_engine\models\yolov8n.onnx");

                if (!File.Exists(path))
                    return;

                _vehicleSession = CreateSession(path, out bool gpu, out string info);
                if (_vehicleSession != null)
                {
                    _vehicleInputName = _vehicleSession.InputMetadata.Keys.FirstOrDefault() ?? "images";
                    IsUsingGpu |= gpu;
                    GpuInfo = info;
                }
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"[YOLO Araç] {ex.Message}");
                _vehicleSession?.Dispose();
                _vehicleSession = null;
            }
        }

        private void LoadPlateModel(string baseDir)
        {
            try
            {
                string path = ResolvePath(
                    baseDir,
                    @"ai_engine\models\yolov8_plate.onnx");

                if (!File.Exists(path))
                    return;

                _plateSession = CreateSession(path, out bool gpu, out string info);
                if (_plateSession != null)
                {
                    _plateInputName = _plateSession.InputMetadata.Keys.FirstOrDefault() ?? "images";
                    IsUsingGpu |= gpu;
                    if (GpuInfo == "CPU" && gpu)
                        GpuInfo = info;
                }
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"[YOLO Plaka] {ex.Message}");
                _plateSession?.Dispose();
                _plateSession = null;
            }
        }

        private static InferenceSession? CreateSession(string modelPath, out bool usingGpu, out string deviceName)
        {
            usingGpu = false;
            deviceName = "CPU";

            if (!File.Exists(modelPath))
                return null;

            // DirectML candidate device IDs:
            // 1: Discrete GPU (NVIDIA RTX 4070 Laptop GPU on dual-GPU laptops)
            // 0: Primary GPU (NVIDIA on single-GPU desktops, or Integrated GPU)
            int[] candidateDevices = new[] { 1, 0 };

            foreach (int devId in candidateDevices)
            {
                try
                {
                    var opt = new SessionOptions();
                    opt.GraphOptimizationLevel = GraphOptimizationLevel.ORT_ENABLE_ALL;
                    opt.AppendExecutionProvider_DML(devId);

                    var session = new InferenceSession(modelPath, opt);
                    usingGpu = true;
                    deviceName = devId == 1
                        ? "NVIDIA GeForce RTX 4070 (DirectML GPU 1)"
                        : $"DirectML GPU (Cihaz {devId})";
                    Debug.WriteLine($"[DirectML GPU] {Path.GetFileName(modelPath)} yüklendi -> {deviceName}");
                    return session;
                }
                catch (Exception ex)
                {
                    Debug.WriteLine($"[DirectML Cihaz {devId}]: {ex.Message}");
                }
            }

            // CPU Fallback
            try
            {
                var cpuOpt = new SessionOptions();
                cpuOpt.GraphOptimizationLevel = GraphOptimizationLevel.ORT_ENABLE_ALL;
                var session = new InferenceSession(modelPath, cpuOpt);
                deviceName = "CPU";
                Debug.WriteLine($"[ONNX CPU] {Path.GetFileName(modelPath)} CPU üzerinde yüklendi");
                return session;
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"[ONNX Hata] {Path.GetFileName(modelPath)} yüklenemedi: {ex.Message}");
                return null;
            }
        }

        public static string ResolvePath(string baseDir, string relativePath)
        {
            string? curr = baseDir;
            for (int depth = 0; depth < 6 && !string.IsNullOrEmpty(curr); depth++)
            {
                string[] candidates =
                {
                    Path.Combine(curr, relativePath),
                    Path.Combine(curr, "0_source", relativePath),
                    Path.Combine(curr, "apps", "aikamera", "0_source", relativePath),
                    Path.Combine(curr, "apps", "aikamera", relativePath),
                    Path.Combine(curr, "aikamera", "0_source", relativePath),
                    Path.Combine(curr, "aikamera", relativePath)
                };

                foreach (string candidate in candidates)
                {
                    if (File.Exists(candidate) || Directory.Exists(candidate))
                        return Path.GetFullPath(candidate);
                }

                curr = Directory.GetParent(curr.TrimEnd(Path.DirectorySeparatorChar, Path.AltDirectorySeparatorChar))?.FullName;
            }

            return Path.GetFullPath(Path.Combine(baseDir, relativePath));
        }

        private void LoadWindowsOcr()
        {
            try
            {
                _winOcrEngine =
                    OcrEngine.TryCreateFromLanguage(
                        new Windows.Globalization.Language("tr-TR"))
                    ?? OcrEngine.TryCreateFromLanguage(
                        new Windows.Globalization.Language("en-US"))
                    ?? OcrEngine.TryCreateFromUserProfileLanguages();
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"[Windows OCR] {ex.Message}");
                _winOcrEngine = null;
            }
        }

        private void LoadTesseract(string baseDir)
        {
            try
            {
                string path = ResolvePath(baseDir, "tessdata");

                if (!Directory.Exists(path))
                    return;

                _tesseractEngine =
                    new TesseractEngine(path, "eng", EngineMode.Default);

                _tesseractEngine.SetVariable(
                    "tessedit_char_whitelist",
                    "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789");

                IsOcrReady = true;
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"[Tesseract] {ex.Message}");
                _tesseractEngine?.Dispose();
                _tesseractEngine = null;
            }
        }

        public bool IsMesafeOlcerAktif { get; set; } = false;

        public void CizimleriUygula(Mat frame)
        {
            if (frame == null || frame.IsDisposed || frame.Empty())
                return;

            // 🚀 SIFIR KİLİT! AI thread'ini veya tracking state'ini ASLA beklemez (< 0.1 ms)
            var tracks = _renderTracks;
            if (tracks == null || tracks.Length == 0)
                return;

            foreach (RenderTrackItem takip in tracks)
            {
                Rect rect = ClipRect(takip.Konum, frame.Size());
                if (rect.Width <= 0 || rect.Height <= 0)
                    continue;

                Cv2.Rectangle(frame, rect, Scalar.LimeGreen, 2);

                string vehicleText = AsciiTemizle($"[{takip.AracTuru}]");
                int upperY = Math.Max(rect.Y - 6, 20);
                Cv2.PutText(
                    frame,
                    vehicleText,
                    new Point(rect.X, upperY),
                    HersheyFonts.HersheySimplex,
                    0.55,
                    Scalar.LimeGreen,
                    2);

                if (takip.PlakaKoseNoktalari != null && takip.PlakaKoseNoktalari.Length == 4)
                {
                    Cv2.Polylines(
                        frame,
                        new Point[][] { takip.PlakaKoseNoktalari },
                        true,
                        new Scalar(255, 140, 0),
                        2);

                    Cv2.PutText(
                        frame,
                        "PLAKA ALANI",
                        new Point(
                            takip.PlakaKoseNoktalari[0].X,
                            Math.Max(takip.PlakaKoseNoktalari[0].Y - 4, 14)),
                        HersheyFonts.HersheySimplex,
                        0.40,
                        new Scalar(255, 140, 0),
                        1);
                }
                else if (takip.PlakaKutusu.HasValue)
                {
                    Rect plate = ClipRect(
                        takip.PlakaKutusu.Value,
                        frame.Size());

                    if (plate.Width > 0 && plate.Height > 0)
                    {
                        Cv2.Rectangle(
                            frame,
                            plate,
                            new Scalar(255, 140, 0),
                            2);

                        Cv2.PutText(
                            frame,
                            "PLAKA ALANI",
                            new Point(
                                plate.X,
                                Math.Max(plate.Y - 4, 14)),
                            HersheyFonts.HersheySimplex,
                            0.40,
                            new Scalar(255, 140, 0),
                            1);
                    }
                }

                string plateText = takip.PlakaMetni;
                int yAlt = Math.Min(
                    rect.Y + rect.Height + 22,
                    frame.Rows - 8);

                var textSize = Cv2.GetTextSize(
                    plateText,
                    HersheyFonts.HersheySimplex,
                    0.65,
                    2,
                    out int baseline);

                Rect bgRect = new(
                    rect.X,
                    Math.Max(0, yAlt - textSize.Height - 4),
                    Math.Min(textSize.Width + 8, Math.Max(1, frame.Cols - rect.X)),
                    Math.Min(textSize.Height + baseline + 6, Math.Max(1, frame.Rows - Math.Max(0, yAlt - textSize.Height - 4))));

                if (bgRect.Width > 0 && bgRect.Height > 0)
                    Cv2.Rectangle(frame, bgRect, Scalar.Black, -1);

                Cv2.PutText(
                    frame,
                    plateText,
                    new Point(rect.X + 4, yAlt),
                    HersheyFonts.HersheySimplex,
                    0.65,
                    Scalar.Red,
                    2);
            }
        }

        public List<TespitEdilenArac> KareyiTara(Mat frame)
        {
            var detections = new List<TespitEdilenArac>();

            if (_disposed || frame == null || frame.IsDisposed || frame.Empty())
                return detections;

            var sw = Stopwatch.StartNew();
            try
            {
                int frameWidth = frame.Cols;
                int frameHeight = frame.Rows;

                List<VehicleDetection> vehicleDetections =
                    IsYoloReady
                        ? YoloAracTespit(frame)
                        : new List<VehicleDetection>();

                // Ağır inference bittikten sonra mevcut track state'in çok küçük snapshot'ını al.
                List<TrackSnapshot> snapshots;
                lock (_lock)
                {
                    snapshots = _aktifTakipler
                        .Select(t => new TrackSnapshot(
                            t.Id,
                            t.Konum,
                            t.AracTuru,
                            t.ToplamOkumaSayisi,
                            t.PlakaKesinlesti,
                            t.SonOcrZamani,
                            t.PlakaKutusu,
                            GetCenter(t.Konum)))
                        .ToList();
                }

                var matchedTrackIds = new HashSet<long>();
                var matchedDetectionIndices = new HashSet<int>();
                var ocrJobs = new List<(TrackSnapshot Track, VehicleDetection Detection)>();
                var directTrackUpdates = new List<(TrackSnapshot Track, VehicleDetection Detection)>();

                for (int trackIndex = 0; trackIndex < snapshots.Count; trackIndex++)
                {
                    TrackSnapshot track = snapshots[trackIndex];
                    int bestDetectionIndex = -1;
                    double bestScore = double.MinValue;

                    for (int detectionIndex = 0; detectionIndex < vehicleDetections.Count; detectionIndex++)
                    {
                        if (matchedDetectionIndices.Contains(detectionIndex))
                            continue;

                        VehicleDetection detection = vehicleDetections[detectionIndex];
                        double iou = CalculateIoU(track.Box, detection.Box);
                        Point center = GetCenter(detection.Box);
                        double dx = track.Center.X - center.X;
                        double dy = track.Center.Y - center.Y;
                        double distanceSquared = dx * dx + dy * dy;

                        if (distanceSquared > MatchDistanceSquared && iou < MinimumIoU)
                            continue;

                        // IoU ağırlıklı, gerektiğinde merkez mesafesi ile tamamlanan skor.
                        double distanceScore = 1.0 - Math.Min(1.0, distanceSquared / MatchDistanceSquared);
                        double score = (iou * 0.70) + (distanceScore * 0.30);

                        if (detection.Type == track.Type)
                            score += 0.10;

                        if (score > bestScore)
                        {
                            bestScore = score;
                            bestDetectionIndex = detectionIndex;
                        }
                    }

                    if (bestDetectionIndex < 0)
                        continue;

                    VehicleDetection matched = vehicleDetections[bestDetectionIndex];
                    matchedDetectionIndices.Add(bestDetectionIndex);
                    matchedTrackIds.Add(track.Id);

                    directTrackUpdates.Add((track, matched));

                    if (!track.Locked && ShouldRunOcr(track, matched.Box))
                    {
                        ocrJobs.Add((track, matched));
                    }
                }

                // Yeni detector sonuçları için track açılmadan önce OCR yapılabilir.
                var newTrackCandidates = new List<(int DetectionIndex, VehicleDetection Detection)>();
                for (int i = 0; i < vehicleDetections.Count; i++)
                {
                    if (!matchedDetectionIndices.Contains(i))
                        newTrackCandidates.Add((i, vehicleDetections[i]));
                }

                // OCR tamamen lock dışında.
                var ocrResults = new List<TrackOcrResult>();

                foreach (var job in ocrJobs)
                {
                    string text = PlakaBolgesiniBulVeOku(
                        frame,
                        job.Detection.Box,
                        out Rect? plateBox,
                        out Point[]? plateCorners);

                    ocrResults.Add(new TrackOcrResult
                    {
                        TrackId = job.Track.Id,
                        VehicleBox = job.Detection.Box,
                        PlateBox = plateBox,
                        PlateCorners = plateCorners,
                        Text = text
                    });
                }

                // Yeni araçlar için ilk OCR de lock dışında.
                var newTrackOcrResults = new List<(VehicleDetection Detection, Rect? PlateBox, Point[]? PlateCorners, string Text)>();
                foreach (var candidate in newTrackCandidates)
                {
                    string text = PlakaBolgesiniBulVeOku(
                        frame,
                        candidate.Detection.Box,
                        out Rect? plateBox,
                        out Point[]? plateCorners);

                    newTrackOcrResults.Add((candidate.Detection, plateBox, plateCorners, text));
                }

                DateTime now = DateTime.UtcNow;

                // Artık sadece küçük state güncellemesi lock altında.
                lock (_lock)
                {
                    foreach (var update in directTrackUpdates)
                    {
                        TakipEdilenPlaka? takip = FindTrack(update.Track.Id);
                        if (takip == null)
                            continue;

                        Rect oldBox = takip.Konum;
                        Rect newBox = update.Detection.Box;

                        takip.Konum = SmoothRect(oldBox, newBox, 0.40, 0.60);
                        takip.AracTuru = update.Detection.Type;
                        takip.KayipKareSayisi = 0;
                        takip.SonGorulme = now;

                        if (takip.PlakaKutusu.HasValue)
                        {
                            Rect plate = takip.PlakaKutusu.Value;
                            int dx = newBox.X - oldBox.X;
                            int dy = newBox.Y - oldBox.Y;
                            takip.PlakaKutusu = new Rect(
                                plate.X + dx,
                                plate.Y + dy,
                                plate.Width,
                                plate.Height);
                        }
                    }

                    foreach (TrackOcrResult result in ocrResults)
                    {
                        TakipEdilenPlaka? takip = FindTrack(result.TrackId);
                        if (takip == null || takip.PlakaKesinlesti)
                            continue;

                        if (result.PlateBox.HasValue)
                        {
                            takip.PlakaKutusu = takip.PlakaKutusu.HasValue
                                ? SmoothRect(takip.PlakaKutusu.Value, result.PlateBox.Value, 0.25, 0.75)
                                : result.PlateBox.Value;
                        }

                        if (result.PlateCorners != null && result.PlateCorners.Length == 4)
                        {
                            takip.PlakaKoseNoktalari = result.PlateCorners;
                        }

                        takip.SonOcrZamani = now;

                        if (!string.IsNullOrWhiteSpace(result.Text))
                        {
                            // 🔍 Aday metin geçerli bir Türk plakasına temizleniyorsa, oylamaya temiz halini dahil et!
                            string cleanedCandidate = PlakaTemizleVeKarisiklikDuzelt(result.Text);
                            string voteKey = !string.IsNullOrWhiteSpace(cleanedCandidate) ? cleanedCandidate : result.Text;

                            takip.ToplamOkumaSayisi++;
                            takip.OkumaOylari.TryGetValue(voteKey, out int vote);
                            takip.OkumaOylari[voteKey] = vote + 1;

                            // 🏆 LİDER SEÇİMİ: Tam ve Geçerli Türk Plakalarına ("59 AGK 891", "34 PA 4216") Öncelik Ver!
                            var validTrLeaders = takip.OkumaOylari
                                .Where(x => IsValidTrPlateString(x.Key))
                                .OrderByDescending(x => x.Value);

                            KeyValuePair<string, int> leader = validTrLeaders.Any()
                                ? validTrLeaders.First()
                                : takip.OkumaOylari.OrderByDescending(x => x.Value).First();

                            takip.Plaka = leader.Key;

                            double ratio =
                                (double)leader.Value / takip.ToplamOkumaSayisi;

                            if (takip.ToplamOkumaSayisi >= VotingCount)
                            {
                                // 🗳️ YARIŞ BİTTİ! 50 okuma tamamlandı.
                                string cleanedWinner = PlakaTemizleVeKarisiklikDuzelt(leader.Key);
                                takip.Plaka = !string.IsNullOrWhiteSpace(cleanedWinner) ? cleanedWinner : leader.Key;
                                takip.PlakaKesinlesti = true;

                                detections.Add(new TespitEdilenArac
                                {
                                    Plaka = takip.Plaka,
                                    AracTuru = takip.AracTuru,
                                    Konum = takip.Konum,
                                    GuvenSkoru = (float)ratio,
                                    TespitZamani = now.ToLocalTime()
                                });

                                // 🧹 BELLEK TEMİZLİĞİ: İşlem bittiği için oylama sözlüğü RAM'den boşaltılıyor!
                                takip.OkumaOylari.Clear();
                            }
                        }
                    }

                    // Yeni track'leri oluştur.
                    var createdTrackIds = new HashSet<long>();

                    foreach (var candidate in newTrackOcrResults)
                    {
                        var takip = new TakipEdilenPlaka
                        {
                            Id = ++_nextTrackId,
                            AracTuru = candidate.Detection.Type,
                            Konum = candidate.Detection.Box,
                            PlakaKutusu = candidate.PlateBox,
                            PlakaKoseNoktalari = candidate.PlateCorners,
                            KayipKareSayisi = 0,
                            IlkGorulme = now,
                            SonGorulme = now,
                            SonOcrZamani = now
                        };

                        if (!string.IsNullOrWhiteSpace(candidate.Text))
                        {
                            takip.Plaka = candidate.Text;
                            takip.OkumaOylari[candidate.Text] = 1;
                            takip.ToplamOkumaSayisi = 1;
                        }

                        _aktifTakipler.Add(takip);
                        createdTrackIds.Add(takip.Id);
                    }

                    // Eşleşmeyen track'ler kayıp frame sayısını artırır.
                    foreach (TakipEdilenPlaka takip in _aktifTakipler)
                    {
                        if (matchedTrackIds.Contains(takip.Id))
                            continue;

                        if (!createdTrackIds.Contains(takip.Id))
                            takip.KayipKareSayisi++;
                    }

                    _aktifTakipler.RemoveAll(t =>
                        t.KayipKareSayisi > MaxMissingFrames ||
                        t.Konum.X < -50 ||
                        t.Konum.Y < -50 ||
                        t.Konum.X + t.Konum.Width > frameWidth + 50 ||
                        t.Konum.Y + t.Konum.Height > frameHeight + 50);

                    // 🚀 UI / VideoDongusu sıfır bekleme (lock-free) için anlık çizim snapshot'ı:
                    var renderList = new List<RenderTrackItem>(_aktifTakipler.Count);
                    foreach (var t in _aktifTakipler)
                    {
                        string plateText;
                        if (t.PlakaKesinlesti)
                        {
                            plateText = $"[ONAYLI] {t.Plaka}";
                        }
                        else if (!string.IsNullOrWhiteSpace(t.Plaka))
                        {
                            plateText = $"[{t.ToplamOkumaSayisi}/{VotingCount}] {t.Plaka}";
                        }
                        else
                        {
                            plateText = "Taranıyor...";
                        }

                        renderList.Add(new RenderTrackItem
                        {
                            Konum = t.Konum,
                            AracTuru = t.AracTuru,
                            PlakaKutusu = t.PlakaKutusu,
                            PlakaKoseNoktalari = t.PlakaKoseNoktalari != null ? (Point[])t.PlakaKoseNoktalari.Clone() : null,
                            PlakaMetni = plateText
                        });
                    }
                    _renderTracks = renderList.ToArray();
                }
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"[PlakaTespitMotoru] {ex.Message}");
            }
            finally
            {
                sw.Stop();
                SonInferenceSuresiMs = sw.Elapsed.TotalMilliseconds;
            }

            return detections;
        }

        private static bool ShouldRunOcr(TrackSnapshot track, Rect newBox)
        {
            if (track.Locked)
                return false;

            // Plaka sabit dursa bile oy pusulası dolmaya devam etmeli.
            return (DateTime.UtcNow - track.LastOcr).TotalMilliseconds >= OcrIntervalMs;
        }

        private TakipEdilenPlaka? FindTrack(long id)
        {
            return _aktifTakipler.FirstOrDefault(t => t.Id == id);
        }

        private List<VehicleDetection> YoloAracTespit(Mat frame)
        {
            var results = new List<VehicleDetection>();
            if (_vehicleSession == null)
                return results;

            try
            {
                using Mat inputBlob = CreateLetterboxBlob(
                    frame,
                    ModelSize,
                    out float scale,
                    out int padX,
                    out int padY);

                Marshal.Copy(inputBlob.Data, _vehicleInputBuffer, 0, _vehicleInputBuffer.Length);

                var inputTensor = new DenseTensor<float>(_vehicleInputBuffer, new[] { 1, 3, ModelSize, ModelSize });
                var inputs = new[] { NamedOnnxValue.CreateFromTensor(_vehicleInputName, inputTensor) };

                using var runResults = _vehicleSession.Run(inputs);
                var outputTensor = runResults.First().AsTensor<float>();

                int dimensions = outputTensor.Dimensions[1];
                int rows = outputTensor.Dimensions[2];
                float[] data = outputTensor.ToArray();

                var boxes = new List<Rect>();
                var confidences = new List<float>();
                var classNames = new List<string>();

                for (int i = 0; i < rows; i++)
                {
                    float maxScore = 0f;
                    int maxClassId = -1;

                    foreach (var kvp in AracSiniflari)
                    {
                        int index = (4 + kvp.Key) * rows + i;
                        if (index >= data.Length)
                            continue;

                        float score = data[index];
                        if (score > maxScore)
                        {
                            maxScore = score;
                            maxClassId = kvp.Key;
                        }
                    }

                    if (maxScore < VehicleConfidence || maxClassId < 0)
                        continue;

                    float cx = (data[i] - padX) / scale;
                    float cy = (data[rows + i] - padY) / scale;
                    float w = data[(2 * rows) + i] / scale;
                    float h = data[(3 * rows) + i] / scale;

                    int left = (int)(cx - w / 2f);
                    int top = (int)(cy - h / 2f);
                    int width = (int)w;
                    int height = (int)h;

                    Rect rect = ClipRect(
                        new Rect(left, top, width, height),
                        frame.Size());

                    if (rect.Width < 45 || rect.Height < 35)
                        continue;

                    boxes.Add(rect);
                    confidences.Add(maxScore);
                    classNames.Add(AracSiniflari[maxClassId]);
                }

                CvDnn.NMSBoxes(
                    boxes,
                    confidences,
                    VehicleConfidence,
                    VehicleNms,
                    out int[] indices);

                foreach (int index in indices)
                {
                    if (index < 0 || index >= boxes.Count)
                        continue;

                    results.Add(new VehicleDetection(
                        boxes[index],
                        classNames[index],
                        confidences[index]));
                }
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"[YOLO Araç] {ex.Message}");
            }

            return results;
        }

        private Rect? YoloPlakaTespit(Mat frame, Rect aracKutusu)
        {
            if (_plateSession == null)
                return null;

            try
            {
                int pX = Math.Max(0, aracKutusu.X);
                int pY = Math.Max(0, aracKutusu.Y + (int)(aracKutusu.Height * 0.15));
                int pW = Math.Min(frame.Cols - pX, aracKutusu.Width);
                int pH = Math.Min(frame.Rows - pY, (int)(aracKutusu.Height * 0.85));

                if (pW < 40 || pH < 20)
                    return null;

                using var vehicleRoi = new Mat(
                    frame,
                    new Rect(pX, pY, pW, pH));

                using Mat inputBlob = CreateLetterboxBlob(
                    vehicleRoi,
                    ModelSize,
                    out float scale,
                    out int padX,
                    out int padY);

                Marshal.Copy(inputBlob.Data, _plateInputBuffer, 0, _plateInputBuffer.Length);

                var inputTensor = new DenseTensor<float>(_plateInputBuffer, new[] { 1, 3, ModelSize, ModelSize });
                var inputs = new[] { NamedOnnxValue.CreateFromTensor(_plateInputName, inputTensor) };

                using var runResults = _plateSession.Run(inputs);
                var outputTensor = runResults.First().AsTensor<float>();

                int dimensions = outputTensor.Dimensions[1];
                int rows = outputTensor.Dimensions[2];
                float[] data = outputTensor.ToArray();

                var candidates = new List<(Rect Box, float Confidence, double PlateColorScore)>();

                for (int i = 0; i < rows; i++)
                {
                    float score = dimensions > 4
                        ? data[(4 * rows) + i]
                        : data[i];

                    if (score < PlateConfidence)
                        continue;

                    float cx = (data[i] - padX) / scale;
                    float cy = (data[rows + i] - padY) / scale;
                    float w = data[(2 * rows) + i] / scale;
                    float h = data[(3 * rows) + i] / scale;

                    Rect local = ClipRect(
                        new Rect(
                            (int)(cx - w / 2f),
                            (int)(cy - h / 2f),
                            (int)w,
                            (int)h),
                        vehicleRoi.Size());

                    if (local.Width < 35 || local.Height < 10)
                        continue;

                    using var candidateMat = new Mat(vehicleRoi, local);
                    double colorScore = RenkliPlakaSeridiSkoru(candidateMat);

                    candidates.Add((local, score, colorScore));
                }

                if (candidates.Count == 0)
                    return null;

                // Renkli şeridi hard filter yapmak yerine skora küçük katkı sağlıyoruz.
                var best = candidates
                    .OrderByDescending(x =>
                        x.Confidence + (x.PlateColorScore * 0.12))
                    .First();

                return new Rect(
                    pX + best.Box.X,
                    pY + best.Box.Y,
                    best.Box.Width,
                    best.Box.Height);
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"[YOLO Plaka] {ex.Message}");
                return null;
            }
        }


        private static Mat CreateLetterboxBlob(
            Mat source,
            int size,
            out float scale,
            out int padX,
            out int padY)
        {
            scale = Math.Min(
                (float)size / source.Cols,
                (float)size / source.Rows);

            int newW = Math.Max(1, (int)Math.Round(source.Cols * scale));
            int newH = Math.Max(1, (int)Math.Round(source.Rows * scale));

            padX = (size - newW) / 2;
            padY = (size - newH) / 2;

            using var resized = new Mat();
            Cv2.Resize(
                source,
                resized,
                new Size(newW, newH),
                0,
                0,
                InterpolationFlags.Linear);

            var padded = new Mat();
            Cv2.CopyMakeBorder(
                resized,
                padded,
                padY,
                size - newH - padY,
                padX,
                size - newW - padX,
                BorderTypes.Constant,
                new Scalar(114, 114, 114));

            Mat blob = CvDnn.BlobFromImage(
                padded,
                1.0 / 255.0,
                new Size(size, size),
                Scalar.All(0),
                true,
                false);

            padded.Dispose();
            return blob;
        }

        private string PlakaBolgesiniBulVeOku(
            Mat frame,
            Rect aracKutusu,
            out Rect? bulunanPlakaKutusu,
            out Point[]? bulunanKoseNoktalari)
        {
            bulunanPlakaKutusu = null;
            bulunanKoseNoktalari = null;

            try
            {
                Rect? yoloPlate = YoloPlakaTespit(
                    frame,
                    aracKutusu);

                if (yoloPlate.HasValue)
                {
                    Rect rawYolo = yoloPlate.Value;
                    int padW = (int)(rawYolo.Width * 0.02);
                    int padH = (int)(rawYolo.Height * 0.02);
                    int px0 = Math.Max(0, rawYolo.X - padW);
                    int py0 = Math.Max(0, rawYolo.Y - padH);
                    int pw0 = Math.Min(frame.Cols - px0, rawYolo.Width + (padW * 2));
                    int ph0 = Math.Min(frame.Rows - py0, rawYolo.Height + (padH * 2));
                    Rect yRect = ClipRect(new Rect(px0, py0, pw0, ph0), frame.Size());

                    // 📐 APP Plaka ve Yarım Kırpma Düzeltici: Plaka en/boy oranı standart 4.4'ten küçükse dikey/yatay sağa genişlet
                    float aspectRatio = yRect.Width / (float)Math.Max(1, yRect.Height);
                    if (aspectRatio < 3.6f)
                    {
                        int targetW = (int)(yRect.Height * 4.4f);
                        int expandedW = Math.Min(frame.Cols - yRect.X, targetW);
                        yRect = new Rect(yRect.X, yRect.Y, expandedW, yRect.Height);
                    }

                    if (yRect.Width >= 25 && yRect.Height >= 10)
                    {
                        bulunanPlakaKutusu = yRect;

                        using var colorPlate = new Mat(frame, yRect);
                        using var corrected = GeometrikDuzeltvePerspektif(colorPlate, out Point2f[]? roiCorners);

                        if (roiCorners != null && roiCorners.Length == 4)
                        {
                            bulunanKoseNoktalari = new Point[]
                            {
                                new((int)roiCorners[0].X + yRect.X, (int)roiCorners[0].Y + yRect.Y),
                                new((int)roiCorners[1].X + yRect.X, (int)roiCorners[1].Y + yRect.Y),
                                new((int)roiCorners[2].X + yRect.X, (int)roiCorners[2].Y + yRect.Y),
                                new((int)roiCorners[3].X + yRect.X, (int)roiCorners[3].Y + yRect.Y)
                            };
                        }
                        else
                        {
                            bulunanKoseNoktalari = new Point[]
                            {
                                new(yRect.X, yRect.Y),
                                new(yRect.X + yRect.Width, yRect.Y),
                                new(yRect.X + yRect.Width, yRect.Y + yRect.Height),
                                new(yRect.X, yRect.Y + yRect.Height)
                            };
                        }
                        using var gray = new Mat();
                        using var enlarged = new Mat();
                        using var claheResult = new Mat();
                        using var clahe = Cv2.CreateCLAHE(2.0, new Size(8, 8));

                        if (corrected.Channels() == 3)
                            Cv2.CvtColor(corrected, gray, ColorConversionCodes.BGR2GRAY);
                        else
                            corrected.CopyTo(gray);

                        Cv2.Resize(
                            gray,
                            enlarged,
                            new Size(
                                Math.Max(60, corrected.Cols * 2),
                                Math.Max(24, corrected.Rows * 2)),
                            0,
                            0,
                            InterpolationFlags.Cubic);

                        clahe.Apply(enlarged, claheResult);

                        string text = OcrCalistir(claheResult);
                        if (!string.IsNullOrWhiteSpace(text))
                            return text;
                    }
                }

                // Klasik fallback: yalnızca YOLO plaka bulamazsa çalışır.
                int searchX = Math.Max(
                    0,
                    aracKutusu.X + (int)(aracKutusu.Width * 0.08));

                int searchW = Math.Min(
                    frame.Cols - searchX,
                    (int)(aracKutusu.Width * 0.84));

                int searchY = Math.Max(
                    0,
                    aracKutusu.Y + (int)(aracKutusu.Height * 0.15));

                int searchH = Math.Min(
                    frame.Rows - searchY,
                    (int)(aracKutusu.Height * 0.85));

                if (searchW < 30 || searchH < 15)
                    return string.Empty;

                var searchRect = new Rect(
                    searchX,
                    searchY,
                    searchW,
                    searchH);

                using var vehicleRoi = new Mat(frame, searchRect);
                using var grayVehicle = new Mat();
                using var denoised = new Mat();
                using var sobelX = new Mat();
                using var threshold = new Mat();
                using var kernel = Cv2.GetStructuringElement(
                    MorphShapes.Rect,
                    new Size(19, 3));
                using var closed = new Mat();

                Cv2.CvtColor(
                    vehicleRoi,
                    grayVehicle,
                    ColorConversionCodes.BGR2GRAY);

                Cv2.BilateralFilter(
                    grayVehicle,
                    denoised,
                    7,
                    50,
                    50);

                Cv2.Sobel(
                    denoised,
                    sobelX,
                    MatType.CV_8U,
                    1,
                    0,
                    3);

                Cv2.Threshold(
                    sobelX,
                    threshold,
                    0,
                    255,
                    ThresholdTypes.Binary | ThresholdTypes.Otsu);

                Cv2.MorphologyEx(
                    threshold,
                    closed,
                    MorphTypes.Close,
                    kernel);

                Cv2.FindContours(
                    closed,
                    out Point[][] contours,
                    out _,
                    RetrievalModes.External,
                    ContourApproximationModes.ApproxSimple);

                var candidates = new List<(Rect Rect, int CharacterCount)>();

                foreach (Point[] contour in contours)
                {
                    Rect rect = Cv2.BoundingRect(contour);
                    double ratio = (double)rect.Width / Math.Max(1, rect.Height);

                    if (ratio < 2.3 || ratio > 6.0 ||
                        rect.Width < 48 ||
                        rect.Height < 12 ||
                        rect.Height > vehicleRoi.Rows * 0.45)
                        continue;

                    using var plateGray = new Mat(grayVehicle, rect);
                    using var charThreshold = new Mat();

                    Cv2.Threshold(
                        plateGray,
                        charThreshold,
                        0,
                        255,
                        ThresholdTypes.BinaryInv | ThresholdTypes.Otsu);

                    Cv2.FindContours(
                        charThreshold,
                        out Point[][] characterContours,
                        out _,
                        RetrievalModes.External,
                        ContourApproximationModes.ApproxSimple);

                    int validChars = 0;

                    foreach (Point[] character in characterContours)
                    {
                        Rect cRect = Cv2.BoundingRect(character);
                        double hRatio = (double)cRect.Height / rect.Height;
                        double wRatio = (double)cRect.Width / rect.Height;

                        if (hRatio >= 0.35 && hRatio <= 0.90 &&
                            wRatio >= 0.12 && wRatio <= 0.85)
                        {
                            validChars++;
                        }
                    }

                    if (validChars >= 4 && validChars <= 10)
                        candidates.Add((rect, validChars));
                }

                if (candidates.Count == 0)
                    return string.Empty;

                Rect bestRect = candidates
                    .OrderByDescending(x => x.CharacterCount)
                    .First()
                    .Rect;

                int leftPadding = (int)(bestRect.Width * 0.16);
                int rightPadding = (int)(bestRect.Width * 0.06);
                int yPadding = (int)(bestRect.Height * 0.06);

                int kX = Math.Max(0, bestRect.X - leftPadding);
                int kY = Math.Max(0, bestRect.Y - yPadding);
                int kW = Math.Min(
                    grayVehicle.Cols - kX,
                    bestRect.Width + leftPadding + rightPadding);
                int kH = Math.Min(
                    grayVehicle.Rows - kY,
                    Math.Max(bestRect.Height, (int)(bestRect.Height * 0.88)));

                bulunanPlakaKutusu = new Rect(
                    searchX + kX,
                    searchY + kY,
                    kW,
                    kH);

                using var plateRoi = new Mat(
                    grayVehicle,
                    new Rect(kX, kY, kW, kH));

                using var enlargedFallback = new Mat();
                using var claheFallback = new Mat();
                using var clahe2 = Cv2.CreateCLAHE(
                    3.0,
                    new Size(8, 8));

                Cv2.Resize(
                    plateRoi,
                    enlargedFallback,
                    new Size(kW * 3, kH * 3),
                    0,
                    0,
                    InterpolationFlags.Cubic);

                clahe2.Apply(
                    enlargedFallback,
                    claheFallback);

                return OcrCalistir(claheFallback);
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"[Plate OCR] {ex.Message}");
                return string.Empty;
            }
        }

        private string OcrCalistir(Mat plateRoi)
        {
            if (plateRoi == null || plateRoi.Empty())
                return string.Empty;

            // Önce Windows OCR.
            if (_winOcrEngine != null)
            {
                try
                {
                    using var bgra = new Mat();

                    if (plateRoi.Channels() == 3)
                        Cv2.CvtColor(
                            plateRoi,
                            bgra,
                            ColorConversionCodes.BGR2BGRA);
                    else if (plateRoi.Channels() == 1)
                        Cv2.CvtColor(
                            plateRoi,
                            bgra,
                            ColorConversionCodes.GRAY2BGRA);
                    else
                        plateRoi.CopyTo(bgra);

                    int size = checked(
                        (int)(bgra.Total() * bgra.ElemSize()));

                    byte[] buffer = ArrayPool<byte>.Shared.Rent(size);

                    try
                    {
                        Marshal.Copy(
                            bgra.Data,
                            buffer,
                            0,
                            size);

                        using var softwareBitmap = new SoftwareBitmap(
                            BitmapPixelFormat.Bgra8,
                            bgra.Cols,
                            bgra.Rows,
                            BitmapAlphaMode.Premultiplied);

                        IBuffer winBuffer =
                            System.Runtime.InteropServices.WindowsRuntime.WindowsRuntimeBufferExtensions.AsBuffer(
                                buffer,
                                0,
                                size);

                        softwareBitmap.CopyFromBuffer(winBuffer);

                        Windows.Media.Ocr.OcrResult result =
                            _winOcrEngine
                                .RecognizeAsync(softwareBitmap)
                                .AsTask()
                                .GetAwaiter()
                                .GetResult();

                        string validTrPlate = PlakaTemizleVeKarisiklikDuzelt(result.Text);
                        if (!string.IsNullOrWhiteSpace(validTrPlate))
                            return validTrPlate;
                    }
                    finally
                    {
                        ArrayPool<byte>.Shared.Return(buffer);
                    }
                }
                catch (Exception ex)
                {
                    Debug.WriteLine($"[Windows OCR] {ex.Message}");
                }
            }

            // Fallback Tesseract.
            if (_tesseractEngine != null && IsOcrReady)
            {
                try
                {
                    using var threshold = new Mat();
                    using var padded = new Mat();

                    if (plateRoi.Channels() == 1)
                    {
                        Cv2.Threshold(
                            plateRoi,
                            threshold,
                            0,
                            255,
                            ThresholdTypes.Binary | ThresholdTypes.Otsu);
                    }
                    else
                    {
                        using var gray = new Mat();
                        Cv2.CvtColor(
                            plateRoi,
                            gray,
                            ColorConversionCodes.BGR2GRAY);
                        Cv2.Threshold(
                            gray,
                            threshold,
                            0,
                            255,
                            ThresholdTypes.Binary | ThresholdTypes.Otsu);
                    }

                    Cv2.CopyMakeBorder(
                        threshold,
                        padded,
                        12,
                        12,
                        12,
                        12,
                        BorderTypes.Constant,
                        Scalar.White);

                    byte[] jpgBytes = padded.ToBytes(".jpg");

                    using var pix = Pix.LoadFromMemory(jpgBytes);
                    using var page = _tesseractEngine.Process(
                        pix,
                        PageSegMode.SingleLine);

                    string corrected =
                        PlakaTemizleVeKarisiklikDuzelt(
                            page.GetText());

                    if (!string.IsNullOrWhiteSpace(corrected))
                        return corrected;
                }
                catch (Exception ex)
                {
                    Debug.WriteLine($"[Tesseract] {ex.Message}");
                }
            }

            return string.Empty;
        }

        private static Mat GeometrikDuzeltvePerspektif(Mat roi, out Point2f[]? srcCornersOut)
        {
            srcCornersOut = null;
            if (roi == null || roi.Empty() || roi.Cols < 25 || roi.Rows < 10)
                return roi?.Clone() ?? new Mat();

            try
            {
                using var gray = new Mat();
                using var binary = new Mat();

                if (roi.Channels() == 3)
                    Cv2.CvtColor(roi, gray, ColorConversionCodes.BGR2GRAY);
                else
                    roi.CopyTo(gray);

                // 🔍 Plaka kenarlarını açılı açılarda bile yakalamak için Adaptive Thresholding
                Cv2.AdaptiveThreshold(
                    gray,
                    binary,
                    255,
                    AdaptiveThresholdTypes.GaussianC,
                    ThresholdTypes.BinaryInv,
                    11,
                    2);

                using var kernel = Cv2.GetStructuringElement(MorphShapes.Rect, new Size(3, 3));
                Cv2.MorphologyEx(binary, binary, MorphTypes.Close, kernel);

                Cv2.FindContours(
                    binary,
                    out Point[][] contours,
                    out _,
                    RetrievalModes.External,
                    ContourApproximationModes.ApproxSimple);

                Point2f[]? srcCorners = null;

                if (contours.Length > 0)
                {
                    Point[] largestContour = contours
                        .OrderByDescending(c => Cv2.ContourArea(c))
                        .First();

                    double area = Cv2.ContourArea(largestContour);
                    if (area > roi.Cols * roi.Rows * 0.15)
                    {
                        double perimeter = Cv2.ArcLength(largestContour, true);
                        Point[] approx = Cv2.ApproxPolyDP(largestContour, 0.03 * perimeter, true);

                        if (approx.Length == 4)
                        {
                            srcCorners = SortCorners(approx.Select(p => new Point2f(p.X, p.Y)).ToArray());
                        }
                        else
                        {
                            RotatedRect rotated = Cv2.MinAreaRect(largestContour);
                            Point2f[] boxPts = rotated.Points();
                            srcCorners = SortCorners(boxPts);
                        }
                    }
                }

                // Fallback: Kontur bulunamazsa varsayılan köşe noktaları
                if (srcCorners == null || srcCorners.Length != 4)
                {
                    srcCorners = new Point2f[]
                    {
                        new(0, 0),
                        new(roi.Cols - 1, 0),
                        new(roi.Cols - 1, roi.Rows - 1),
                        new(0, roi.Rows - 1)
                    };
                }

                srcCornersOut = srcCorners;

                // 📐 Açılı resmi düzgün 4:1 standart plaka dikdörtgenine çevirme genişlikleri
                float topW = Distance(srcCorners[0], srcCorners[1]);
                float botW = Distance(srcCorners[3], srcCorners[2]);
                float leftH = Distance(srcCorners[0], srcCorners[3]);
                float rightH = Distance(srcCorners[1], srcCorners[2]);

                float targetW = Math.Max(topW, botW);
                float targetH = Math.Max(leftH, rightH);

                if (targetW / Math.Max(1.0f, targetH) < 2.0f)
                {
                    targetH = targetW / 4.4f;
                }

                if (targetW < 30 || targetH < 10)
                    return roi.Clone();

                Point2f[] dstCorners =
                {
                    new(0, 0),
                    new(targetW - 1, 0),
                    new(targetW - 1, targetH - 1),
                    new(0, targetH - 1)
                };

                // 🔮 3D PERSPEKTİF DÜZLEŞTİRME DÖNÜŞÜMÜ (WarpPerspective)
                using Mat perspectiveMat = Cv2.GetPerspectiveTransform(srcCorners, dstCorners);
                Mat result = new Mat();
                Cv2.WarpPerspective(
                    roi,
                    result,
                    perspectiveMat,
                    new Size((int)targetW, (int)targetH),
                    InterpolationFlags.Cubic,
                    BorderTypes.Replicate);

                // ✂️ Siyah Plakalık Plastik Çerçevesini Temizleme (2% Inner Trim)
                int trimX = (int)(result.Cols * 0.02);
                int trimY = (int)(result.Rows * 0.02);
                int trimW = result.Cols - (trimX * 2);
                int trimH = result.Rows - (trimY * 2);

                if (trimW > 25 && trimH > 10)
                {
                    using var trimmed = new Mat(result, new Rect(trimX, trimY, trimW, trimH));
                    return trimmed.Clone();
                }

                return result;
            }
            catch
            {
                return roi.Clone();
            }
        }

        private static Point2f[] SortCorners(Point2f[] pts)
        {
            if (pts.Length != 4)
                return pts;

            var result = new Point2f[4];

            float[] sum = pts.Select(p => p.X + p.Y).ToArray();
            result[0] = pts[Array.IndexOf(sum, sum.Min())]; // Sol Üst
            result[2] = pts[Array.IndexOf(sum, sum.Max())]; // Sağ Alt

            float[] diff = pts.Select(p => p.Y - p.X).ToArray();
            result[1] = pts[Array.IndexOf(diff, diff.Min())]; // Sağ Üst
            result[3] = pts[Array.IndexOf(diff, diff.Max())]; // Sol Alt

            return result;
        }

        private static Point[] SortCornersPoints(Point[] pts)
        {
            if (pts.Length != 4)
                return pts;

            Point2f[] ptsF = pts.Select(p => new Point2f(p.X, p.Y)).ToArray();
            Point2f[] sortedF = SortCorners(ptsF);
            return sortedF.Select(p => new Point((int)p.X, (int)p.Y)).ToArray();
        }

        private static float Distance(Point2f a, Point2f b)
        {
            float dx = a.X - b.X;
            float dy = a.Y - b.Y;
            return MathF.Sqrt(dx * dx + dy * dy);
        }

        private static Rect SmoothRect(Rect oldRect, Rect newRect, double newWeight, double oldWeight)
        {
            int x = (int)(newRect.X * newWeight + oldRect.X * oldWeight);
            int y = (int)(newRect.Y * newWeight + oldRect.Y * oldWeight);
            int width = (int)(newRect.Width * newWeight + oldRect.Width * oldWeight);
            int height = (int)(newRect.Height * newWeight + oldRect.Height * oldWeight);

            return new Rect(
                x,
                y,
                Math.Max(1, width),
                Math.Max(1, height));
        }

        private static Point GetCenter(Rect rect)
        {
            return new Point(
                rect.X + rect.Width / 2,
                rect.Y + rect.Height / 2);
        }

        private static double CalculateIoU(Rect a, Rect b)
        {
            int x1 = Math.Max(a.X, b.X);
            int y1 = Math.Max(a.Y, b.Y);
            int x2 = Math.Min(a.X + a.Width, b.X + b.Width);
            int y2 = Math.Min(a.Y + a.Height, b.Y + b.Height);

            int intersectionWidth = Math.Max(0, x2 - x1);
            int intersectionHeight = Math.Max(0, y2 - y1);
            double intersection = intersectionWidth * intersectionHeight;

            double union =
                (double)a.Width * a.Height +
                (double)b.Width * b.Height -
                intersection;

            return union <= 0 ? 0 : intersection / union;
        }

        private static Rect ClipRect(Rect rect, Size size)
        {
            int x = Math.Max(0, rect.X);
            int y = Math.Max(0, rect.Y);
            int right = Math.Min(size.Width, rect.X + rect.Width);
            int bottom = Math.Min(size.Height, rect.Y + rect.Height);

            return right > x && bottom > y
                ? new Rect(x, y, right - x, bottom - y)
                : new Rect();
        }

        private static double RenkliPlakaSeridiSkoru(Mat plate)
        {
            if (plate == null || plate.Empty() || plate.Cols < 30 || plate.Rows < 10)
                return 0;

            try
            {
                int leftWidth = Math.Max(1, (int)(plate.Cols * 0.32));

                using var left = new Mat(
                    plate,
                    new Rect(0, 0, leftWidth, plate.Rows));

                using var hsv = new Mat();
                using var blueMask = new Mat();
                using var redMask1 = new Mat();
                using var redMask2 = new Mat();
                using var redMask = new Mat();

                Cv2.CvtColor(
                    left,
                    hsv,
                    ColorConversionCodes.BGR2HSV);

                Cv2.InRange(
                    hsv,
                    new Scalar(95, 60, 50),
                    new Scalar(135, 255, 255),
                    blueMask);

                Cv2.InRange(
                    hsv,
                    new Scalar(0, 70, 50),
                    new Scalar(12, 255, 255),
                    redMask1);

                Cv2.InRange(
                    hsv,
                    new Scalar(165, 70, 50),
                    new Scalar(180, 255, 255),
                    redMask2);

                Cv2.BitwiseOr(
                    redMask1,
                    redMask2,
                    redMask);

                int blue = Cv2.CountNonZero(blueMask);
                int red = Cv2.CountNonZero(redMask);
                int total = Math.Max(1, left.Rows * left.Cols);

                return Math.Min(1.0, (double)(blue + red) / total / 0.05);
            }
            catch
            {
                return 0;
            }
        }

        private static bool IsValidTrPlateString(string text)
        {
            if (string.IsNullOrWhiteSpace(text)) return false;
            string[] parts = text.Split(' ', StringSplitOptions.RemoveEmptyEntries);
            return parts.Length == 3 &&
                   parts[0].Length == 2 && char.IsDigit(parts[0][0]) && char.IsDigit(parts[0][1]) &&
                   parts[1].Length >= 1 && parts[1].Length <= 3 && parts[1].All(char.IsLetter) &&
                   parts[2].Length >= 2 && parts[2].Length <= 4 && parts[2].All(char.IsDigit);
        }

        private static string BasicCleanText(string input)
        {
            if (string.IsNullOrWhiteSpace(input))
                return string.Empty;

            string cleaned = Regex.Replace(input.ToUpperInvariant(), @"[^A-Z0-9\s]", " ").Trim();
            cleaned = Regex.Replace(cleaned, @"\s+", " ");
            return cleaned.Length >= 3 ? cleaned : string.Empty;
        }

        private static string AsciiTemizle(string input)
        {
            if (string.IsNullOrEmpty(input))
                return string.Empty;

            return input
                .Replace("ç", "c").Replace("Ç", "C")
                .Replace("ğ", "g").Replace("Ğ", "G")
                .Replace("ı", "i").Replace("İ", "I")
                .Replace("ö", "o").Replace("Ö", "O")
                .Replace("ş", "s").Replace("Ş", "S")
                .Replace("ü", "u").Replace("Ü", "U");
        }

        private static string PlakaTemizleVeKarisiklikDuzelt(string hamMetin)
        {
            if (string.IsNullOrWhiteSpace(hamMetin))
                return string.Empty;

            string merged =
                hamMetin
                    .Replace("\r\n", " ")
                    .Replace("\n", " ");

            string cleaned = Regex.Replace(
                merged.ToUpperInvariant(),
                @"[^A-Z0-9\s]",
                " ").Trim();

            if (cleaned.Length < 4)
                return string.Empty;

            Match spaced = Regex.Match(
                cleaned,
                @"\b(0[1-9]|[1-7][0-9]|8[01])\s+([A-Z]{1,3})\s+(\d{2,4})\b");

            if (spaced.Success)
            {
                return $"{spaced.Groups[1].Value} {spaced.Groups[2].Value} {spaced.Groups[3].Value}";
            }

            string compact = Regex.Replace(cleaned, @"\s+", "");

            if (compact.Length >= 7 &&
                !char.IsDigit(compact[0]) &&
                char.IsDigit(compact[1]) &&
                char.IsDigit(compact[2]))
            {
                compact = compact[1..];
            }

            if (compact.StartsWith("TR", StringComparison.Ordinal) && compact.Length >= 6)
                compact = compact[2..];

            // 🔢 Plaka sonundaki harf karışıklıklarını ('O'->'0', 'I'->'1', 'L'->'1') Regex'ten önce ön-düzelt
            char[] cArr = compact.ToCharArray();
            for (int i = cArr.Length - 1; i >= 0 && i >= cArr.Length - 4; i--)
            {
                if (!char.IsDigit(cArr[i]))
                {
                    char converted = HarfiSayiyaCevir(cArr[i]);
                    if (char.IsDigit(converted))
                        cArr[i] = converted;
                }
            }
            string convertedCompact = new(cArr);

            for (int k = convertedCompact.Length; k >= 6; k--)
            {
                string candidate = convertedCompact[..k];
                Match exact = Regex.Match(
                    candidate,
                    @"^(0[1-9]|[1-7][0-9]|8[01])([A-Z]{1,3})(\d{2,4})$");

                if (exact.Success)
                {
                    string city = exact.Groups[1].Value;
                    string letters = exact.Groups[2].Value;
                    string digits = exact.Groups[3].Value;

                    if (IsValidTrPlateFormat(city, letters, digits))
                    {
                        return $"{city} {letters} {digits}";
                    }
                }
            }

            if (compact.Length >= 6 && compact.Length <= 10)
            {
                string best = string.Empty;
                int bestChanges = int.MaxValue;

                for (int letterLength = 1; letterLength <= 3; letterLength++)
                {
                    for (int numberLength = 2; numberLength <= 4; numberLength++)
                    {
                        int targetLength = 2 + letterLength + numberLength;
                        if (targetLength > compact.Length)
                            continue;

                        char[] chars = compact[..targetLength].ToCharArray();
                        int changes = 0;

                        if (!char.IsDigit(chars[0]))
                        {
                            chars[0] = HarfiSayiyaCevir(chars[0]);
                            changes++;
                        }

                        if (!char.IsDigit(chars[1]))
                        {
                            chars[1] = HarfiSayiyaCevir(chars[1]);
                            changes++;
                        }

                        for (int i = 2; i < 2 + letterLength; i++)
                        {
                            if (char.IsDigit(chars[i]))
                            {
                                chars[i] = SayiyiHarfeCevir(chars[i]);
                                changes++;
                            }
                        }

                        for (int i = 2 + letterLength; i < chars.Length; i++)
                        {
                            if (!char.IsDigit(chars[i]))
                            {
                                chars[i] = HarfiSayiyaCevir(chars[i]);
                                changes++;
                            }
                        }

                        string candidate = new(chars);
                        Match match = Regex.Match(
                            candidate,
                            @"^(0[1-9]|[1-7][0-9]|8[01])([A-Z]{1,3})(\d{2,4})$");

                        if (match.Success)
                        {
                            string city = match.Groups[1].Value;
                            string letters = match.Groups[2].Value;
                            string digits = match.Groups[3].Value;

                            if (IsValidTrPlateFormat(city, letters, digits) && changes < bestChanges)
                            {
                                bestChanges = changes;
                                best = $"{city} {letters} {digits}";
                            }
                        }
                    }
                }

                if (!string.IsNullOrWhiteSpace(best))
                    return best;
            }

            return string.Empty;
        }

        private static bool IsValidTrPlateFormat(string city, string letters, string digits)
        {
            if (string.IsNullOrEmpty(city) || string.IsNullOrEmpty(letters) || string.IsNullOrEmpty(digits))
                return false;

            if (!int.TryParse(city, out int cityCode) || cityCode < 1 || cityCode > 81)
                return false;

            // TR Plaka Standartları:
            // 1 Harf: 3 veya 4 rakam (Örn: 34 A 1234)
            if (letters.Length == 1 && (digits.Length < 3 || digits.Length > 4))
                return false;

            // 2 Harf: 2, 3 veya 4 rakam (Örn: 06 NA 12, 06 NA 123, 34 CY 0580)
            if (letters.Length == 2 && (digits.Length < 2 || digits.Length > 4))
                return false;

            // 3 Harf: EN FAZLA 2 VEYA 3 RAKAM (Örn: 02 AGZ 04 veya 02 AGZ 049) - ASLA 4 RAKAM OLAMAZ!
            if (letters.Length == 3 && (digits.Length < 2 || digits.Length > 3))
                return false;

            return true;
        }

        private static char HarfiSayiyaCevir(char c)
        {
            return c switch
            {
                'O' or 'D' or 'Q' => '0',
                'I' or 'L' or 'T' => '1',
                'Z' => '2',
                'S' => '5',
                'G' => '6',
                'B' => '8',
                _ => c
            };
        }

        private static char SayiyiHarfeCevir(char c)
        {
            return c switch
            {
                '0' => 'O',
                '1' => 'I',
                '2' => 'Z',
                '5' => 'S',
                '6' => 'G',
                '8' => 'B',
                _ => c
            };
        }

        public void Dispose()
        {
            if (_disposed)
                return;

            _disposed = true;

            lock (_lock)
            {
                _aktifTakipler.Clear();
            }

            _vehicleSession?.Dispose();
            _vehicleSession = null;

            _plateSession?.Dispose();
            _plateSession = null;

            _tesseractEngine?.Dispose();
            _tesseractEngine = null;

            GC.SuppressFinalize(this);
        }
    }
}
