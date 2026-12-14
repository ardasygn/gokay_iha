using GokayNavControl.Services;

namespace GokayNavControl.Pages
{
    public partial class DroneRemotePage : ContentPage
    {
        private readonly MavlinkService _mavlink = MavlinkService.Instance;

        // Kumanda Ekseni Anlık Değerleri
        private short _pitch = 0;
        private short _roll = 0;
        private short _yaw = 0;
        private short _throttle = 500; // Varsayılan %50 denge
        private bool _isAutoHover = false;

        private IDispatcherTimer? _sendTimer;

        public DroneRemotePage()
        {
            InitializeComponent();
            BindingContext = _mavlink.Telemetry;

            _mavlink.Telemetry.PropertyChanged += (s, e) =>
            {
                if (e.PropertyName == nameof(_mavlink.Telemetry.IsArmed))
                {
                    MainThread.BeginInvokeOnMainThread(UpdateArmButtonUI);
                }
                else if (e.PropertyName == nameof(_mavlink.Telemetry.IsLinkLost)
                    && _mavlink.Telemetry.IsLinkLost)
                {
                    MainThread.BeginInvokeOnMainThread(ResetManualControlSafetyState);
                }
            };

            _mavlink.ManualControlSafetyStopped += () =>
            {
                MainThread.BeginInvokeOnMainThread(ResetManualControlSafetyState);
            };
        }

        protected override void OnAppearing()
        {
            base.OnAppearing();
            UpdateArmButtonUI();

            _sendTimer = Dispatcher.CreateTimer();
            _sendTimer.Interval = TimeSpan.FromMilliseconds(50); // 20 Hz
            _sendTimer.Tick += SendTimer_Tick;
            _sendTimer.Start();
        }

        protected override void OnDisappearing()
        {
            base.OnDisappearing();

            if (_sendTimer != null)
            {
                _sendTimer.Stop();
                _sendTimer.Tick -= SendTimer_Tick;
                _sendTimer = null;
            }

            // Sayfadan çıkarken kumandayı nötre al (basılı kalan tuş kalmasın)
            ResetManualControlSafetyState();
        }

        private void ResetManualControlSafetyState()
        {
            _pitch = 0;
            _roll = 0;
            _yaw = 0;
            _throttle = 500;
            _isAutoHover = false;
            SliderThrottle.Value = 500;
            BtnHover.BackgroundColor = Color.FromArgb("#0F3D3A");
            BtnHover.Text = "🛡️\nSABİT";
        }

        // Dikey tutulursa "telefonu yatay çevirin" uyarısını göster
        protected override void OnSizeAllocated(double width, double height)
        {
            base.OnSizeAllocated(width, height);
            if (width > 0 && height > 0)
            {
                RotateHint.IsVisible = height > width;
            }
        }

        private async void SendTimer_Tick(object? sender, EventArgs e)
        {
            if (!_mavlink.Telemetry.IsConnected || _mavlink.Telemetry.IsLinkLost) return;

            ushort buttonsMask = 0;
            if (_pitch != 0 || _roll != 0 || _yaw != 0) buttonsMask |= 1;
            if (_isAutoHover) buttonsMask |= 8;
            if (Math.Abs(_throttle - 500) > 30) buttonsMask |= 16;

            await _mavlink.SendManualControlAsync(_pitch, _roll, _throttle, _yaw, buttonsMask);
        }

        private void UpdateArmButtonUI()
        {
            if (_mavlink.Telemetry.IsArmed)
            {
                BtnArmDisarm.Text = "🛑 DISARM  ·  MOTORLARI DURDUR";
                BtnArmDisarm.BackgroundColor = Color.FromArgb("#E11D48");
            }
            else
            {
                BtnArmDisarm.Text = "⚡ ARM  ·  MOTORLARI AÇ";
                BtnArmDisarm.BackgroundColor = Color.FromArgb("#059669");
            }
        }

        // Yükselt/alçal bırakılınca gaz, slider'ın gösterdiği değere döner
        private void RestoreThrottle() => _throttle = (short)Math.Round(SliderThrottle.Value);

        // ================= SOL KUMANDA: GAZ (THROTTLE) & YAW =================
        private void OnThrottleUpPressed(object? sender, EventArgs e) => _throttle = 750;
        private void OnThrottleUpReleased(object? sender, EventArgs e) => RestoreThrottle();

        private void OnThrottleDownPressed(object? sender, EventArgs e) => _throttle = 250;
        private void OnThrottleDownReleased(object? sender, EventArgs e) => RestoreThrottle();

        private void OnYawLeftPressed(object? sender, EventArgs e) => _yaw = -600;
        private void OnYawLeftReleased(object? sender, EventArgs e) => _yaw = 0;

        private void OnYawRightPressed(object? sender, EventArgs e) => _yaw = 600;
        private void OnYawRightReleased(object? sender, EventArgs e) => _yaw = 0;

        private void OnHoverClicked(object? sender, EventArgs e)
        {
            _isAutoHover = !_isAutoHover;
            BtnHover.BackgroundColor = _isAutoHover ? Color.FromArgb("#059669") : Color.FromArgb("#0F3D3A");
            BtnHover.Text = _isAutoHover ? "🛡️\nAÇIK" : "🛡️\nSABİT";
        }

        // ================= SAĞ KUMANDA: PITCH & ROLL =================
        private void OnPitchFwdPressed(object? sender, EventArgs e) => _pitch = 600;
        private void OnPitchFwdReleased(object? sender, EventArgs e) => _pitch = 0;

        private void OnPitchBackPressed(object? sender, EventArgs e) => _pitch = -600;
        private void OnPitchBackReleased(object? sender, EventArgs e) => _pitch = 0;

        private void OnRollLeftPressed(object? sender, EventArgs e) => _roll = -600;
        private void OnRollLeftReleased(object? sender, EventArgs e) => _roll = 0;

        private void OnRollRightPressed(object? sender, EventArgs e) => _roll = 600;
        private void OnRollRightReleased(object? sender, EventArgs e) => _roll = 0;

        private void OnNeutralClicked(object? sender, EventArgs e)
        {
            _pitch = 0;
            _roll = 0;
            _yaw = 0;
            _throttle = 500;
            SliderThrottle.Value = 500;
        }

        private void OnSliderThrottleValueChanged(object? sender, ValueChangedEventArgs e)
        {
            _throttle = (short)Math.Round(e.NewValue);
            int percent = (int)Math.Round((_throttle / 1000.0) * 100);
            LblThrottleValue.Text = $"%{percent}";
        }

        // ================= OPERASYONEL BUTONLAR =================
        private async void BtnArmDisarm_Clicked(object? sender, EventArgs e)
        {
            bool willArm = !_mavlink.Telemetry.IsArmed;
            await _mavlink.SendArmDisarmAsync(willArm);
        }

        private async void BtnTakeoff_Clicked(object? sender, EventArgs e)
        {
            bool confirm = await DisplayAlertAsync("Otonom Kalkış", "Dron 10 metre irtifaya otonom kalkış yapacak. Onaylıyor musunuz?", "Kalkış Yap", "İptal");
            if (confirm)
            {
                await _mavlink.SendTakeoffAsync(10.0f);
            }
        }

        private async void BtnLand_Clicked(object? sender, EventArgs e)
        {
            await _mavlink.SendLandAsync();
        }

        private async void BtnRtl_Clicked(object? sender, EventArgs e)
        {
            await _mavlink.SendRtlAsync();
        }

        private async void BtnToggleMode_Clicked(object? sender, EventArgs e)
        {
            if (_mavlink.Telemetry.FlightMode == "GUIDED")
            {
                await _mavlink.SendSetModeManualAsync();
            }
            else
            {
                await _mavlink.SendSetModeGuidedAsync();
            }
        }

        private async void BtnEmergencyStop_Clicked(object? sender, EventArgs e)
        {
            bool confirm = await DisplayAlertAsync("ACİL MOTOR KESME", "DİKKAT: Motorlar havada derhal durdurulacaktır! Acil durum motor kesmeyi onaylıyor musunuz?", "EVET, KES", "İptal");
            if (confirm)
            {
                await _mavlink.SendEmergencyStopAsync();
            }
        }
    }
}
