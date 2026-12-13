﻿using aikamera.motorlar;
using aikamera.sayfalar;
using System.Windows;
using System.Windows.Media;

namespace aikamera
{
    public partial class ModSecimi : Window
    {
        public ModSecimi()
        {
            InitializeComponent();
        }

        private void Window_Loaded(object sender, RoutedEventArgs e)
        {
            // Giriş yapan kullanıcının adını ve yetkisini kutulara doldur
            if (!string.IsNullOrEmpty(kullanici.isim))
            {
                TxtKullaniciAdi.Text = kullanici.isim;
                LblKullaniciBaslik.Text = kullanici.isim;
            }

            TxtYetkiDurumu.Text = kullanici.yetki;

            // YETKİ KONTROLÜ VE BLUR AYARI
            if (kullanici.yetki != "Admin")
            {
                // Admin değilse: Butonu kilitle ve Blur yarıçapını 5 yap (Bulanıklaştır)
                Dronebuton.Background = Brushes.Red;
                Dronebuton.Content = "Erişim Yok";

                MyBorder.Radius = 5; // Doğrudan Radius değerini değiştiriyoruz
            }
            else
            {
                // Admin ise: Bulanıklığı 0 yap (Tamamen net olsun)
                MyBorder.Radius = 0;
            }
        }

        private void BtnCikis_Click(object sender, RoutedEventArgs e)
        {
            // 1. Kullanıcı oturum değişkenlerini sıfırla
            kullanici.isim = null;
            kullanici.sifre = null;
            kullanici.mail = null;
            kullanici.yetki = null;

            // 2. DPAPI şifreli kimlik bilgilerini ve varsa eski düz metin dosyayı sil
            try
            {
                SecureStorageHelper.Delete("credentials.dpapi");
                string legacyPath = System.IO.Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "ayarlar.json");
                if (System.IO.File.Exists(legacyPath))
                {
                    System.IO.File.Delete(legacyPath);
                }
            }
            catch (Exception ex)
            {
                System.Diagnostics.Debug.WriteLine("Kimlik dosyası silinemedi: " + ex.Message);
            }

            // 3. Giriş ekranına geri dön
            MainWindow anamenu = new MainWindow();
            anamenu.Show();
            this.Close();
        }

        private void BtnDroneAc_Click(object sender, RoutedEventArgs e)
        {
            if (kullanici.yetki == "Admin")
            {
                DroneWindow DronePenceresi = new DroneWindow();
                DronePenceresi.Show();
                this.Close();
            }
            else
            {
                MessageBox.Show($"Erişim izniniz bulunmamaktadır. \nYetkiniz {kullanici.yetki} düzeyinde.", "Yetkisiz Erişim", MessageBoxButton.OK, MessageBoxImage.Warning);
            }
        }

        private void BtnKameraAc_Click(object sender, RoutedEventArgs e)
        {
            KameraWindow kameraPenceresi = new KameraWindow();
            kameraPenceresi.Show();
            this.Close();
        }
    }
}