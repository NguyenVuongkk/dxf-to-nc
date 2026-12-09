using Xunit;
namespace KtdCam.Core.Tests;
public class SmokeTests
{
    [Fact]
    public void Assembly_LoadDuoc() => Assert.Equal("KtdCam.Core", typeof(KtdCam.Core.AssemblyMarker).Assembly.GetName().Name);
}
