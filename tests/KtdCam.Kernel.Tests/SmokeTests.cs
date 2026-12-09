using Xunit;
namespace KtdCam.Kernel.Tests;
public class SmokeTests
{
    [Fact]
    public void Assembly_LoadDuoc() => Assert.Equal("KtdCam.Kernel", typeof(KtdCam.Kernel.AssemblyMarker).Assembly.GetName().Name);
}
