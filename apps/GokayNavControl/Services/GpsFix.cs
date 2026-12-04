namespace GokayNavControl.Services
{
    /// <summary>
    /// Tek bir GLOBAL_POSITION_INT mesajından alınan tutarlı konum anlık görüntüsü.
    /// </summary>
    /// <param name="Latitude">Enlem (derece, WGS84)</param>
    /// <param name="Longitude">Boylam (derece, WGS84)</param>
    /// <param name="RelativeAltitudeM">Kalkış noktasına göre irtifa (metre)</param>
    /// <param name="HeadingDeg">Yön (0-360 derece); bilinmiyorsa NaN</param>
    /// <param name="ReceivedUtc">Paketin alındığı an (UTC)</param>
    public readonly record struct GpsFix(
        double Latitude,
        double Longitude,
        double RelativeAltitudeM,
        double HeadingDeg,
        DateTime ReceivedUtc);

    /// <summary>Uçuş izindeki tek nokta.</summary>
    public readonly record struct TrackPoint(double Latitude, double Longitude);
}
