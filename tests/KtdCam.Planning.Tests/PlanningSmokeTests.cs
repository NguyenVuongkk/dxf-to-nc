using KtdCam.Planning;
using Xunit;

namespace KtdCam.Planning.Tests;

public sealed class PlanningSmokeTests
{
    [Fact]
    public void Module_Loads() => Assert.Equal("KtdCam.Planning", PlanningModule.Name);
}
