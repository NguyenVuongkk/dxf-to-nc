using KtdCam.Core.Abstractions;
using KtdCam.Dxf;
using KtdCam.Pipeline;
using Microsoft.Extensions.DependencyInjection;

namespace KtdCam.App;

/// <summary>Điểm vào ứng dụng WPF; đăng ký DI (T20).</summary>
public partial class App : System.Windows.Application
{
    public static IServiceProvider Services { get; private set; } = null!;

    protected override void OnStartup(System.Windows.StartupEventArgs e)
    {
        Services = new ServiceCollection()
            .AddKtdCam()
            .AddSingleton<IDxfImporter, DxfImporter>()
            .BuildServiceProvider();
        base.OnStartup(e);
    }
}
