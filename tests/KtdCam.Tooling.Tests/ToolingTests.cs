using KtdCam.Core.Model;
using Xunit;

namespace KtdCam.Tooling.Tests;

public sealed class ToolingTests
{
    [Fact]
    public void Acceptance_A6061_D6_Z3_Vc200_Fz004_ClampsRpmTo10000_AndFeed1200()
    {
        var calc = new CuttingDataCalculator();
        var tool = new Tool(3, "Flat EM D6 Z3", ToolType.FlatEndMill, 6.0, 3, 18.0);
        var machine = DefaultToolingData.CreateDefaultMachineConfig() with { MaxRpm = 10000, MaxFeed = 5000 };

        var result = calc.Calculate(vc: 200, fz: 0.04, plungeFactor: 0.3, tool, machine);

        // S_raw = 200 * 1000 / (pi * 6) = 10610.33 -> clamped to 10000
        Assert.Equal(10000, result.Rpm);
        // F = 0.04 * 3 * 10000 = 1200
        Assert.Equal(1200, result.FeedXY);
        Assert.Equal(360, result.FeedZ);
        Assert.Contains(result.Issues, i => i.Severity == Severity.Info && i.Code == "RPM_CLAMPED");
    }

    [Fact]
    public void CalculateFromMaterialTable_SupportsAllFourDefaultMaterials()
    {
        var calc = new CuttingDataCalculator();
        var table = DefaultToolingData.CreateDefaultMaterialTable();
        var machine = DefaultToolingData.CreateDefaultMachineConfig();
        var tool = new Tool(3, "Flat EM D6 Z3", ToolType.FlatEndMill, 6.0, 3, 18.0);

        foreach (string matId in new[] { "A6061", "Bakelite", "FR4", "Durostone" })
        {
            var res = calc.Calculate(matId, tool, table, machine);
            Assert.True(res.Rpm > 0, $"RPM should be > 0 for {matId}");
            Assert.True(res.FeedXY > 0, $"FeedXY should be > 0 for {matId}");
            Assert.DoesNotContain(res.Issues, i => i.Severity == Severity.Error);
        }
    }

    [Fact]
    public void ToolingConfigStore_CreatesDefaultsAndRoundTrips()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"ktdcam_tooling_{Guid.NewGuid():N}");
        try
        {
            var store = new ToolingConfigStore(tempDir);

            var toolsRes = store.LoadOrCreateTools();
            var matsRes = store.LoadOrCreateMaterials();
            var machRes = store.LoadOrCreateMachine();

            Assert.True(toolsRes.IsSuccess);
            Assert.True(matsRes.IsSuccess);
            Assert.True(machRes.IsSuccess);
            Assert.True(File.Exists(Path.Combine(tempDir, ToolingConfigStore.ToolsFileName)));
            Assert.True(File.Exists(Path.Combine(tempDir, ToolingConfigStore.MaterialsFileName)));
            Assert.True(File.Exists(Path.Combine(tempDir, ToolingConfigStore.MachineFileName)));

            // Second load reads from disk cleanly without CONFIG_CREATED_DEFAULT
            var toolsReload = store.LoadOrCreateTools();
            Assert.True(toolsReload.IsSuccess);
            Assert.Equal(toolsRes.Value!.Tools.Count, toolsReload.Value!.Tools.Count);
            Assert.Empty(toolsReload.Issues);
        }
        finally
        {
            if (Directory.Exists(tempDir))
            {
                Directory.Delete(tempDir, recursive: true);
            }
        }
    }

    [Fact]
    public void MalformedJson_ReturnsVietnameseErrorWithLineNumber()
    {
        string brokenJson = "{\n  \"maxRpm\": 12000,\n  \"maxFeed\": BROKEN_TOKEN\n}";

        var result = ToolingConfigStore.Deserialize<MachineConfig>(brokenJson, "machine.json");

        Assert.False(result.IsSuccess);
        var error = Assert.Single(result.Issues);
        Assert.Equal(Severity.Error, error.Severity);
        Assert.Equal("CONFIG_JSON_SYNTAX", error.Code);
        Assert.Contains("dòng 3", error.MessageVi);
    }
}
