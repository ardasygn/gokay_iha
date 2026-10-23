namespace GokayNavControl.Services
{
    /// <summary>
    /// Uygulama ömrü boyunca yaşayan uçuş izi deposu (son <see cref="MaxPoints"/> GPS noktası).
    /// Harita sekmesi kapatılıp açılsa bile iz korunur; uygulama kapanınca silinir (diske yazılmaz).
    /// Thread-safe: <see cref="AddFix"/> UDP alma iş parçacığından, okuma UI iş parçacığından çağrılır.
    /// </summary>
    public sealed class FlightTrackService
    {
        public static FlightTrackService Instance { get; } = new();

        public const int MaxPoints = 500;

        /// <summary>Havada asılı kalırken aynı noktanın tekrar tekrar eklenmesini önler.</summary>
        public const double MinSpacingM = 0.5;

        private readonly object _lock = new();
        private readonly List<TrackPoint> _points = new(MaxPoints + 1);
        private long _totalAdded;
        private int _epoch;
        private GpsFix? _latestFix;

        /// <summary>Son geçerli GPS fix'i (geçersiz koordinatlar hiç saklanmaz).</summary>
        public GpsFix? LatestFix
        {
            get { lock (_lock) return _latestFix; }
        }

        public int Count
        {
            get { lock (_lock) return _points.Count; }
        }

        /// <summary>MavlinkService.GlobalPositionReceived olay işleyicisi.</summary>
        public void AddFix(GpsFix fix)
        {
            if (!MapTelemetry.IsValidCoordinate(fix.Latitude, fix.Longitude)) return;

            lock (_lock)
            {
                _latestFix = fix;

                var p = new TrackPoint(fix.Latitude, fix.Longitude);
                if (_points.Count > 0 && DistanceM(_points[^1], p) < MinSpacingM) return;

                _points.Add(p);
                _totalAdded++;
                if (_points.Count > MaxPoints) _points.RemoveAt(0);
            }
        }

        public void Clear()
        {
            lock (_lock)
            {
                _points.Clear();
                _totalAdded = 0;
                _epoch++;
            }
        }

        /// <summary>
        /// Çağıranın bildiği durumdan bu yana eklenen noktaları döndürür.
        /// Epoch değiştiyse (temizlendi) veya aradaki fark tampondan büyükse tüm iz (<see cref="TrackDelta.IsFull"/>) döner.
        /// </summary>
        public TrackDelta GetDelta(int knownEpoch, long knownTotal)
        {
            lock (_lock)
            {
                long newCount = _totalAdded - knownTotal;
                bool full = knownEpoch != _epoch || newCount < 0 || newCount > _points.Count;

                TrackPoint[] pts;
                if (full)
                {
                    pts = _points.ToArray();
                }
                else if (newCount == 0)
                {
                    pts = Array.Empty<TrackPoint>();
                }
                else
                {
                    pts = _points.GetRange(_points.Count - (int)newCount, (int)newCount).ToArray();
                }

                return new TrackDelta(_epoch, _totalAdded, pts, full);
            }
        }

        private static double DistanceM(TrackPoint a, TrackPoint b)
        {
            // Kısa mesafeler için eşdikdörtgen yaklaşım yeterlidir.
            const double R = 6371000.0;
            double lat1 = a.Latitude * Math.PI / 180.0;
            double lat2 = b.Latitude * Math.PI / 180.0;
            double x = (b.Longitude - a.Longitude) * Math.PI / 180.0 * Math.Cos((lat1 + lat2) / 2.0);
            double y = lat2 - lat1;
            return Math.Sqrt(x * x + y * y) * R;
        }
    }

    public readonly record struct TrackDelta(int Epoch, long Total, IReadOnlyList<TrackPoint> Points, bool IsFull);
}
