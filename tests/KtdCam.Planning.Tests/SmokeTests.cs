using Xunit;
namespace KtdCam.Planning.Tests;
public class SmokeTests
{
    [Fact]
    public void Assembly_LoadDuoc() => Assert.Equal("KtdCam.Planning", typeof(KtdCam.Planning.AssemblyMarker).Assembly.GetName().Name);
}
