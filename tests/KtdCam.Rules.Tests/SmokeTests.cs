using Xunit;
namespace KtdCam.Rules.Tests;
public class SmokeTests
{
    [Fact]
    public void Assembly_LoadDuoc() => Assert.Equal("KtdCam.Rules", typeof(KtdCam.Rules.AssemblyMarker).Assembly.GetName().Name);
}
