namespace GokayNavControl;

public partial class App : Application
{
    public App()
    {
        InitializeComponent();

        // MAVLink GPS konum verilerini uçuş izi servisine (FlightTrackService) bağla.
        // Böylece harita sekmesi açık olmasa bile uçuş izi arka planda toplanmaya devam eder.
        Services.MavlinkService.Instance.GlobalPositionReceived += Services.FlightTrackService.Instance.AddFix;
    }

    protected override Window CreateWindow(IActivationState? activationState)
    {
        return new Window(new AppShell());
    }
}
