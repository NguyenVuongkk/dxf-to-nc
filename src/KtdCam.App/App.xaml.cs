using KtdCam.Pipeline;
using Microsoft.Extensions.DependencyInjection;

namespace KtdCam.App;

/// <summary>Điểm vào ứng dụng WPF; đăng ký DI (T20). ViewModel/UI do T17 bổ sung.</summary>
public partial class App : System.Windows.Application
{
    public static IServiceProvider Services { get; private set; } = null!;

    protected override void OnStartup(System.Windows.StartupEventArgs e)
    {
        Services = new ServiceCollection().AddKtdCam().BuildServiceProvider();
        base.OnStartup(e);
    }
}
