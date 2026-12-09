using KtdCam.Core.Abstractions;
using KtdCam.Kernel;
using KtdCam.Kernel.Strategies;
using KtdCam.Planning;
using KtdCam.Post;
using Microsoft.Extensions.DependencyInjection;

namespace KtdCam.Pipeline;

public static class ServiceCollectionExtensions
{
    /// <summary>Đăng ký các dịch vụ đã có. Importer DXF (T03), Simulator (T16), ProjectIO (T19) và chiến lược T09–T12 do mô-đun tương ứng tự đăng ký.</summary>
    public static IServiceCollection AddKtdCam(this IServiceCollection s)
    {
        s.AddSingleton<IGeometryKernel, Clipper2Kernel>();
        s.AddSingleton<ISetupTransform, SetupTransform>();
        s.AddSingleton<IToolpathStrategy>(p => new ContourStrategy(p.GetRequiredService<IGeometryKernel>()));
        s.AddSingleton<IToolpathStrategy>(p => new PocketOffsetStrategy(p.GetRequiredService<IGeometryKernel>()));
        s.AddSingleton<IPostProcessor, FanucPost>();
        s.AddSingleton<IGcodeValidator, FanucValidator>();
        s.AddSingleton<IAutoPlanner>(p => new KtdAutoPlanner(p.GetRequiredService<IGeometryKernel>()));
        s.AddSingleton<ISimulator, KtdCam.Sim.SimpleSimulator>();
        s.AddSingleton<IProjectStore, KtdCam.ProjectIO.JsonProjectStore>();
        s.AddSingleton<CamPipeline>();
        return s;
    }
}
