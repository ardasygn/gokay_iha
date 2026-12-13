using aikamera.motorlar;
using System.IO;
using System.Text;
using System.Text.Encodings.Web; 
using System.Text.Json;
using System.Text.RegularExpressions;
using System.Text.Unicode;
using System.Windows;
using System.Windows.Input;
using System.Windows.Media;



namespace aikamera.sayfalar
{
    public partial class MainWindow : Window
    {
        public MainWindow()
        {
            InitializeComponent();
            this.Loaded += MainWindow_Loaded;
        }

        private void MainWindow_Loaded(object sender, RoutedEventArgs e)
        {
            FirewallHelper.GuvenlikDuvariKontrolEtVeIzinIste();
            OtomatikGirisKontrol();
        }
        public class AyarModeli
        {
            public string? KullaniciAdi { get; set; }
            public string? Sifre { get; set; }
            
           
        }
        private const string CredentialsDpapiFile = "credentials.dpapi";

        private static void MigrateLegacyCredentialsIfFound()
        {
            string legacyPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "ayarlar.json");
            if (!File.Exists(legacyPath)) return;

            try
            {
                string jsonIcerik = File.ReadAllText(legacyPath, Encoding.UTF8);
                if (!string.IsNullOrWhiteSpace(jsonIcerik))
                {
                    var ayarlar = JsonSerializer.Deserialize<AyarModeli>(jsonIcerik);
                    if (ayarlar != null && !string.IsNullOrEmpty(ayarlar.KullaniciAdi))
                    {
                        SecureStorageHelper.SaveJson(CredentialsDpapiFile, ayarlar);
                    }
                }
            }
            catch (Exception ex)
            {
                System.Diagnostics.Debug.WriteLine("Eski kimlik bilgisi taşınamadı: " + ex.Message);
            }
            finally
            {
                try { File.Delete(legacyPath); } catch { }
            }
        }

        private async void OtomatikGirisKontrol()
        {
            try
            {
                MigrateLegacyCredentialsIfFound();

                var ayarlar = SecureStorageHelper.LoadJson<AyarModeli>(CredentialsDpapiFile);
                if (ayarlar != null && !string.IsNullOrEmpty(ayarlar.KullaniciAdi))
                {
                    kullanici.isim = ayarlar.KullaniciAdi;
                    kullanici.sifre = ayarlar.Sifre ?? string.Empty;
                    kullanici.yetki = await hesap.hesapveri(kullanici.isim, kullanici.sifre, "yetki");

                    ModSecimi modEkrani = new ModSecimi();
                    modEkrani.Show();
                    this.Close();
                }
            }
            catch (Exception ex)
            {
                System.Diagnostics.Debug.WriteLine("Otomatik giriş okunamadı: " + ex.Message);
            }
        }
    
        // Pencereyi fareyle sürükleme
        private void Window_MouseDown(object sender, MouseButtonEventArgs e)
        {
            if (e.ChangedButton == MouseButton.Left)
                this.DragMove();
        }

        private void BtnClose_Click(object sender, RoutedEventArgs e)
        {
            this.Close();
        }

        private void BtnMinimize_Click(object sender, RoutedEventArgs e)
        {
            this.WindowState = WindowState.Minimized;
        }

        private void BtnTabLogin_Click(object sender, RoutedEventArgs e)
        {
            PanelLogin.Visibility = Visibility.Visible;
            PanelRegister.Visibility = Visibility.Collapsed;

            BtnTabLogin.Background = (SolidColorBrush)FindResource("PrimaryBrush");
            BtnTabLogin.Foreground = Brushes.White;

            BtnTabRegister.Background = Brushes.Transparent;
            BtnTabRegister.Foreground = (SolidColorBrush)FindResource("TextSecondary");
        }

        private void BtnTabRegister_Click(object sender, RoutedEventArgs e)
        {
            PanelLogin.Visibility = Visibility.Collapsed;
            PanelRegister.Visibility = Visibility.Visible;

            BtnTabRegister.Background = (SolidColorBrush)FindResource("PrimaryBrush");
            BtnTabRegister.Foreground = Brushes.White;

            BtnTabLogin.Background = Brushes.Transparent;
            BtnTabLogin.Foreground = (SolidColorBrush)FindResource("TextSecondary");
        }

        
        // API Bağlantı Butonlar
       

        private async void BtnLogin_Click(object sender, RoutedEventArgs e)
        {
            string username = TxtLoginUsername.Text;
            string password = TxtLoginPassword.Password;
            bool rememberMe = ChkRememberMe.IsChecked ?? false;


           if(await hesap.hesapgiris(username, password))
            {
                kullanici.isim = username;
                kullanici.sifre = password;
                
                kullanici.yetki = await hesap.hesapveri(kullanici.isim,kullanici.sifre,"yetki");
                if(rememberMe == true)
                {
                    hatirla();
                }
                ModSecimi window = new ModSecimi();
                window.Show();
                this.Close();


            }
            else
            {
                TxtLoginPassword.Password = string.Empty;
                string hata = !string.IsNullOrEmpty(hesap.SonHataMesaji) ? hesap.SonHataMesaji : "Hatalı Giriş, Tekrar deneyin.";
                MessageBox.Show(hata, "Giriş Başarısız", MessageBoxButton.OK, MessageBoxImage.Warning);
            }

            
        }

        public void hatirla()
        {
            var veri = new AyarModeli
            {
                KullaniciAdi = kullanici.isim,
                Sifre = kullanici.sifre
            };

            SecureStorageHelper.SaveJson(CredentialsDpapiFile, veri);

            // Eski düz metin ayarlar dosyası kalmışsa temizle
            string legacyPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "ayarlar.json");
            try
            {
                if (File.Exists(legacyPath)) File.Delete(legacyPath);
            }
            catch { }
        }

        private async void BtnRegister_Click(object sender, RoutedEventArgs e)
        {
            string fullName = TxtRegFullName.Text.Trim();
            string email = TxtRegEmail.Text.Trim();
            string password = TxtRegPassword.Password;
            string confirmPassword = TxtRegPasswordConfirm.Password;
            if (string.IsNullOrWhiteSpace(fullName) || string.IsNullOrWhiteSpace(email) || string.IsNullOrWhiteSpace(password))
            {
                MessageBox.Show("Lütfen tüm alanları doldurunuz.", "Uyarı", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }
            string isimDeseni = @"^[a-zA-ZçÇğĞıİöÖşŞüÜ\s]{2,50}$";
            if (!Regex.IsMatch(fullName, isimDeseni))
            {
                MessageBox.Show("Ad Soyad alanında yalnızca harf ve boşluk kullanılabilir (2-50 karakter).", "Geçersiz İsim", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }
            fullName = Regex.Replace(fullName, @"\s+", " ");
            // 4. Şifre eşleşme kontrolü
            if (password != confirmPassword)
            {
                MessageBox.Show("Girdiğiniz şifreler birbiriyle uyuşmuyor!", "Şifre Hatası", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }
            if (await hesap.hesapkayitol(fullName, password, email))
            {
                kullanici.isim = fullName;
                kullanici.yetki = await hesap.hesapveri(kullanici.isim, kullanici.sifre, "yetki");
                ModSecimi window = new ModSecimi();
                window.Show();
                this.Close();
            }
            else
            {
                MessageBox.Show("Kayıt Olunamadı. Bilgilerinizi kontrol edip tekrar deneyin.", "Hata", MessageBoxButton.OK, MessageBoxImage.Error);
            }
        }

        private void ForgotPassword_MouseDown(object sender, MouseButtonEventArgs e)
        {
            MessageBox.Show("İLETİŞİME GEÇİNİZ \n GÖKAY");
        }
    }
}