using KtdCam.Rules;
using Xunit;

namespace KtdCam.Rules.Tests;

public sealed class RulesSmokeTests
{
    [Fact]
    public void Module_Loads() => Assert.Equal("KtdCam.Rules", RulesModule.Name);
}
