using Xunit;
namespace KtdCam.Tooling.Tests;
public class SmokeTests
{
    [Fact]
    public void Assembly_LoadDuoc() => Assert.Equal("KtdCam.Tooling", typeof(KtdCam.Tooling.AssemblyMarker).Assembly.GetName().Name);
}
