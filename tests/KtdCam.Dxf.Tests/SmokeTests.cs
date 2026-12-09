using Xunit;
namespace KtdCam.Dxf.Tests;
public class SmokeTests
{
    [Fact]
    public void Assembly_LoadDuoc() => Assert.Equal("KtdCam.Dxf", typeof(KtdCam.Dxf.AssemblyMarker).Assembly.GetName().Name);
}
