using KtdCam.Post;
using Xunit;

namespace KtdCam.Post.Tests;

public sealed class PostSmokeTests
{
    [Fact]
    public void Module_Loads() => Assert.Equal("KtdCam.Post", PostModule.Name);
}
