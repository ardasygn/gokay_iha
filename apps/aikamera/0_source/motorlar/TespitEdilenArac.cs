using OpenCvSharp;
using System;

namespace aikamera.motorlar
{
    /// <summary>
    /// Kamera görüntüsünden tespit edilen araç ve plaka bilgilerini temsil eden model sınıfı.
    /// </summary>
    public class TespitEdilenArac
    {
        public string Plaka { get; set; } = string.Empty;
        public string AracTuru { get; set; } = "Otomobil";
        public Rect Konum { get; set; }
        public float GuvenSkoru { get; set; } = 1.0f;
        public DateTime TespitZamani { get; set; } = DateTime.Now;

        public override string ToString()
        {
            return $"[{TespitZamani:HH:mm:ss}] {AracTuru} - Plaka: {Plaka} (%{(int)(GuvenSkoru * 100)})";
        }
    }
}