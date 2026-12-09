using Xunit;
namespace KtdCam.ProjectIO.Tests;
public class SmokeTests
{
    [Fact]
    public void Assembly_LoadDuoc() => Assert.Equal("KtdCam.ProjectIO", typeof(KtdCam.ProjectIO.AssemblyMarker).Assembly.GetName().Name);
}
