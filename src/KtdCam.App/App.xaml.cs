using System.Windows;
using KtdCam.App.Platform;
using KtdCam.App.Services;
using KtdCam.App.ViewModels;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Dxf;
using KtdCam.Kernel;
using KtdCam.Kernel.Strategies;
using KtdCam.Planning;
using KtdCam.Post;
using KtdCam.ProjectIO;
using KtdCam.Rules;
using KtdCam.Sim;
using KtdCam.Tooling;
using Microsoft.Extensions.DependencyInjection;
using Microsoft.Extensions.Hosting;

namespace KtdCam.App;

/// <summary>
/// Điểm khởi chạy WPF sử dụng Generic Host + DI đầy đủ toàn bộ pipeline CAM (T17/T20).
/// </summary>
public partial class App : Application
{
    private IHost? _host;

    protected override async void OnStartup(StartupEventArgs e)
    {
        base.OnStartup(e);

        _host = Host.CreateDefaultBuilder(e.Args)
            .ConfigureServices((_, services) =>
            {
                services.AddSingleton(_ => new ToolingConfigStore());
                services.AddSingleton(sp =>
                {
                    var store = sp.GetRequiredService<ToolingConfigStore>();
                    return store.LoadOrCreateTools().Value ?? DefaultToolingData.CreateDefaultToolLibrary();
                });
                services.AddSingleton(sp =>
                {
                    var store = sp.GetRequiredService<ToolingConfigStore>();
                    return store.LoadOrCreateMaterials().Value ?? DefaultToolingData.CreateDefaultMaterialTable();
                });
                services.AddSingleton(sp =>
                {
                    var store = sp.GetRequiredService<ToolingConfigStore>();
                    return store.LoadOrCreateMachine().Value ?? DefaultToolingData.CreateDefaultMachineConfig();
                });
                services.AddSingleton(_ => RuleSet.CreateDefault());

                // T02 + T03: NetDxfImporter tích hợp ArcFitter.FitArcs
                services.AddSingleton<IDxfImporter>(sp =>
                {
                    var mach = sp.GetRequiredService<MachineConfig>();
                    return new NetDxfImporter((pts, tol, layer) =>
                        ArcFitter.FitArcs(pts, tol, mach.MaxArcRadius, isClosed: false, layer: layer));
                });

                // T04: AutoPlanner
                services.AddSingleton<IAutoPlanner, KtdAutoPlanner>();

                // T06 + T07–T12: Kernel + 7 Strategies
                services.AddSingleton<IGeometryKernel>(sp =>
                    new Clipper2Kernel(sp.GetRequiredService<MachineConfig>().MaxArcRadius));
                services.AddSingleton<ContourStrategy>();
                services.AddSingleton<IToolpathStrategy, FacingStrategy>();
                services.AddSingleton<IToolpathStrategy>(sp => sp.GetRequiredService<ContourStrategy>());
                services.AddSingleton<IToolpathStrategy, PocketOffsetStrategy>();
                services.AddSingleton<IToolpathStrategy, PocketZigzagStrategy>();
                services.AddSingleton<IToolpathStrategy, DrillStrategy>();
                services.AddSingleton<IToolpathStrategy, HelixBoreStrategy>();
                services.AddSingleton<IToolpathStrategy>(sp =>
                    new ChamferStrategy(sp.GetRequiredService<IGeometryKernel>(), sp.GetRequiredService<ContourStrategy>()));

                // T13 + T14: Planning
                services.AddSingleton<ISetupTransform, SetupTransform>();
                services.AddSingleton<ILinker, Linker>();

                // T15: Post + Validator
                services.AddSingleton<IPostProcessor, FanucPost>();
                services.AddSingleton<IGcodeValidator, FanucValidator>();

                // T16 + T19: Simulator + ProjectIO
                services.AddSingleton<Simulator>();
                services.AddSingleton<ISimulator>(sp => sp.GetRequiredService<Simulator>());
                services.AddSingleton<IProjectStore, JsonProjectStore>();

                // T17 + T20: UI Services & ViewModels
                services.AddSingleton<IFileDialogService, WpfFileDialogService>();
                services.AddSingleton<ICamWorkflowService, CamPipelineService>();

                services.AddTransient<MainViewModel>();
                services.AddTransient<MainWindow>();
            })
            .Build();

        await _host.StartAsync();

        var mainWindow = _host.Services.GetRequiredService<MainWindow>();
        MainWindow = mainWindow;
        mainWindow.Show();
    }

    protected override async void OnExit(ExitEventArgs e)
    {
        if (_host is not null)
        {
            await _host.StopAsync(TimeSpan.FromSeconds(2));
            _host.Dispose();
            _host = null;
        }

        base.OnExit(e);
    }
}
