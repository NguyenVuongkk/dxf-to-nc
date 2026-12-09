using KtdCam.Core.Abstractions;
using KtdCam.Core.Model;
using KtdCam.Dxf;
using KtdCam.Kernel;
using KtdCam.Kernel.Strategies;
using KtdCam.Planning;
using KtdCam.Post;
using KtdCam.Sim;
using KtdCam.Tooling;
using Microsoft.Extensions.DependencyInjection;

namespace KtdCam.Pipeline;

public static class ServiceCollectionExtensions
{
    /// <summary>
    /// Đăng ký đầy đủ toàn bộ dịch vụ KTD-CAM (T02–T20):
    /// DXF (T03), Tooling (T05), Kernel (T06), 7 chiến lược (T07–T12), Setup/AutoRules/Linker (T04, T13, T14),
    /// Post/Validator Fanuc (T15), Simulator hình thang (T16), ProjectIO (T19) và CamPipeline (T20).
    /// </summary>
    public static IServiceCollection AddKtdCam(this IServiceCollection s)
    {
        // T05: Dao, vật liệu, cấu hình máy (%APPDATA%\KtdCam\)
        s.AddSingleton(_ => new ToolingConfigStore());
        s.AddSingleton<CuttingDataCalculator>();
        s.AddSingleton(p => p.GetRequiredService<ToolingConfigStore>().LoadOrCreateTools().Value
                            ?? DefaultToolingData.CreateDefaultToolLibrary());
        s.AddSingleton(p => p.GetRequiredService<ToolingConfigStore>().LoadOrCreateMaterials().Value
                            ?? DefaultToolingData.CreateDefaultMaterialTable());
        s.AddSingleton(p => p.GetRequiredService<ToolingConfigStore>().LoadOrCreateMachine().Value
                            ?? DefaultToolingData.CreateDefaultMachineConfig());

        // T03: Import DXF (tự động dùng ArcFitting.FitArcs của T02 cho Ellipse/Spline)
        s.AddSingleton<IDxfImporter>(_ => new NetDxfImporter());

        // T06 + T13: Kernel Clipper2 (stateless) & biến đổi gá 2 mặt
        s.AddSingleton<IGeometryKernel, Clipper2Kernel>();
        s.AddSingleton<ISetupTransform, SetupTransform>();

        // T07–T12: Toàn bộ 7 chiến lược gia công
        s.AddSingleton(p => new ContourStrategy(p.GetRequiredService<IGeometryKernel>()));
        s.AddSingleton<IToolpathStrategy>(p => p.GetRequiredService<ContourStrategy>());
        s.AddSingleton<IToolpathStrategy>(p => new PocketOffsetStrategy(p.GetRequiredService<IGeometryKernel>()));
        s.AddSingleton<IToolpathStrategy>(p => new PocketZigzagStrategy(p.GetRequiredService<IGeometryKernel>()));
        s.AddSingleton<IToolpathStrategy, DrillStrategy>();
        s.AddSingleton<IToolpathStrategy, HelixBoreStrategy>();
        s.AddSingleton<IToolpathStrategy, FacingStrategy>();
        s.AddSingleton<IToolpathStrategy>(p => new ChamferStrategy(
            p.GetRequiredService<IGeometryKernel>(),
            p.GetRequiredService<ContourStrategy>()));

        // T04, T15, T16, T19, T20
        s.AddSingleton<IAutoPlanner>(p => new KtdAutoPlanner(p.GetRequiredService<IGeometryKernel>()));
        s.AddSingleton<IPostProcessor, FanucPost>();
        s.AddSingleton<IGcodeValidator, FanucValidator>();
        s.AddSingleton<ISimulator>(_ => new Simulator());
        s.AddSingleton<IProjectStore, KtdCam.ProjectIO.JsonProjectStore>();
        s.AddSingleton<CamPipeline>();
        return s;
    }
}
