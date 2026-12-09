using Xunit;
namespace KtdCam.Post.Tests;
public class SmokeTests
{
    [Fact]
    public void Assembly_LoadDuoc() => Assert.Equal("KtdCam.Post", typeof(KtdCam.Post.AssemblyMarker).Assembly.GetName().Name);
}
