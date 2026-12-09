using Xunit;
namespace KtdCam.Sim.Tests;
public class SmokeTests
{
    [Fact]
    public void Assembly_LoadDuoc() => Assert.Equal("KtdCam.Sim", typeof(KtdCam.Sim.AssemblyMarker).Assembly.GetName().Name);
}
