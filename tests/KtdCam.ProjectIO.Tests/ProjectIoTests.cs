using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using Xunit;

namespace KtdCam.ProjectIO.Tests;

public sealed class ProjectIoTests
{
    private static CamProject BuildSampleProject(string dxfPath, string dxfHash)
    {
        var input = new JobInput(dxfPath, 5, "A6061", 5.0, 5.0, OriginMode.LowerLeftOf91, FlipAxis.AboutX);
        var frame = new PartFrame(new Point2D(0, 0), new Point2D(220, 160), new Point2D(10, 10), new Point2D(210, 10));
        var setups = new List<Setup>
        {
            new("S1", "MẶT TRƯỚC", "G54", FlipAxis.None, OriginMode.LowerLeftOf91, 5.2, 0.2),
            new("S2", "MẶT SAU", "G55", FlipAxis.AboutX, OriginMode.LowerLeftOf91, 5.2, 0.2),
        };
        var cut = new CutParams(0.5, 0.5, 0.1, 0.03, 1200, 300, 10000, 50, 2, CutDirection.Climb);
        var ops = new List<Operation>
        {
            new("OP1", "Khỏa mặt S1", OpKind.Facing, "S1", 1, ["C91"], cut, new FacingParams(5, 70, false, 0)),
            new("OP2", "Hốc F0.5", OpKind.PocketOffset, "S1", 3, ["C_F05"], cut, new PocketParams(50, 0, EntryMode.Helix, 3, 2, true)),
            new("OP3", "Khoan Ø3.4", OpKind.Drill, "S1", 10, ["H1"], cut, new DrillParams(DrillCycleType.G83, 1.5, 0, 3.3, 3.5, true)),
            new("OP4", "Vát C0.5", OpKind.Chamfer, "S1", 13, ["H1"], cut, new ChamferParams(0.5, 0.3)),
            new("OP5", "Biên dạng 91", OpKind.Contour, "S1", 3, ["C91"], cut, new ContourParams(ContourSide.Outside, 3, 0.3, 4, 4, 0.5, true)),
        };
        var contours = new List<Contour>
        {
            new("C91", [new Segment(SegmentKind.Line, new Point2D(0, 0), new Point2D(220, 0))], false, "91"),
        };
        var circles = new List<CircleFeature>
        {
            new("H1", new Point2D(10, 10), 1.7, "Ø3.4"),
        };
        var job = new CamJob(input, frame, setups, ops, contours, circles, []);
        var tools = new ToolLibrary("Test", [new Tool(3, "EM D6", ToolType.FlatEndMill, 6, 3, 18)]);

        return new CamProject(
            JsonProjectStore.CurrentSchemaVersion,
            dxfHash,
            input,
            job,
            tools,
            new DateTimeOffset(2026, 12, 1, 8, 0, 0, TimeSpan.Zero));
    }

    [Fact]
    public void SaveAndLoad_RoundTripsAllPolymorphicStrategyParamsEqually()
    {
        string dir = Path.Combine(Path.GetTempPath(), $"ktdcam_proj_{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        try
        {
            string dxfPath = Path.Combine(dir, "part.dxf");
            File.WriteAllText(dxfPath, "DUMMY DXF CONTENT V1");
            string hash = DxfHasher.ComputeFileSha256(dxfPath);

            string projPath = Path.Combine(dir, "job.ktdcam");
            var store = new JsonProjectStore();
            var original = BuildSampleProject(dxfPath, hash);

            store.Save(projPath, original);
            var loadResult = store.LoadWithValidation(projPath);

            Assert.True(loadResult.IsSuccess);
            Assert.Empty(loadResult.Issues);

            var loaded = loadResult.Project!;
            Assert.Equal(original.SchemaVersion, loaded.SchemaVersion);
            Assert.Equal(original.DxfSha256Hash, loaded.DxfSha256Hash);
            Assert.Equal(original.Input, loaded.Input);
            Assert.Equal(original.Job.Setups.Count, loaded.Job.Setups.Count);
            Assert.Equal(original.Job.Operations.Count, loaded.Job.Operations.Count);

            for (int i = 0; i < original.Job.Operations.Count; i++)
            {
                Assert.Equal(original.Job.Operations[i].Id, loaded.Job.Operations[i].Id);
                Assert.Equal(original.Job.Operations[i].Params, loaded.Job.Operations[i].Params);
            }
        }
        finally
        {
            Directory.Delete(dir, recursive: true);
        }
    }

    [Fact]
    public void LoadWithValidation_DetectsModifiedDxfHashAsWarning()
    {
        string dir = Path.Combine(Path.GetTempPath(), $"ktdcam_hash_{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        try
        {
            string dxfPath = Path.Combine(dir, "part.dxf");
            File.WriteAllText(dxfPath, "DXF VERSION 1");
            string hash = DxfHasher.ComputeFileSha256(dxfPath);

            string projPath = Path.Combine(dir, "job.ktdcam");
            var store = new JsonProjectStore();
            store.Save(projPath, BuildSampleProject(dxfPath, hash));

            // Sửa file DXF sau khi lưu dự án
            File.WriteAllText(dxfPath, "DXF VERSION 2 MODIFIED");

            var loadResult = store.LoadWithValidation(projPath);
            Assert.True(loadResult.IsSuccess);
            Assert.Contains(loadResult.Issues, i => i.Severity == Severity.Warning && i.Code == "DXF_HASH_MISMATCH");
        }
        finally
        {
            Directory.Delete(dir, recursive: true);
        }
    }

    [Fact]
    public void LoadWithValidation_MigratesSchemaV0_AndRejectsFutureSchema()
    {
        string dir = Path.Combine(Path.GetTempPath(), $"ktdcam_schema_{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        try
        {
            string projPath = Path.Combine(dir, "v0.ktdcam");
            var store = new JsonProjectStore();
            store.Save(projPath, BuildSampleProject(string.Empty, string.Empty));

            // Giả lập schema v0
            string textV0 = File.ReadAllText(projPath).Replace("\"schemaVersion\": 1", "\"schemaVersion\": 0");
            File.WriteAllText(projPath, textV0);

            var migrated = store.LoadWithValidation(projPath);
            Assert.True(migrated.IsSuccess);
            Assert.Equal(JsonProjectStore.CurrentSchemaVersion, migrated.Project!.SchemaVersion);
            Assert.Contains(migrated.Issues, i => i.Code == "PROJECT_SCHEMA_MIGRATED");

            // Giả lập schema tương lai v99
            string textV99 = File.ReadAllText(projPath).Replace("\"schemaVersion\": 0", "\"schemaVersion\": 99");
            File.WriteAllText(projPath, textV99);

            var unsupported = store.LoadWithValidation(projPath);
            Assert.False(unsupported.IsSuccess);
            Assert.Contains(unsupported.Issues, i => i.Severity == Severity.Error && i.Code == "PROJECT_SCHEMA_UNSUPPORTED");
        }
        finally
        {
            Directory.Delete(dir, recursive: true);
        }
    }

    [Fact]
    public void UndoStack_SupportsDoUndoRedo_Merging_AndMaxCapacity100()
    {
        var stack = new UndoStack(maxCapacity: 100);
        int value = 0;

        // Gộp lệnh liên tiếp có cùng mergeKey
        stack.Execute(new PropertyChangeCommand<int>("Đổi độ sâu", 0, 1, v => value = v, mergeKey: "depth"));
        stack.Execute(new PropertyChangeCommand<int>("Đổi độ sâu", 1, 2, v => value = v, mergeKey: "depth"));
        stack.Execute(new PropertyChangeCommand<int>("Đổi độ sâu", 2, 5, v => value = v, mergeKey: "depth"));

        Assert.Equal(5, value);
        Assert.Equal(1, stack.UndoCount);

        Assert.True(stack.Undo());
        Assert.Equal(0, value);
        Assert.True(stack.Redo());
        Assert.Equal(5, value);

        // Kiểm tra giới hạn 100 lệnh
        stack.Clear();
        for (int i = 1; i <= 150; i++)
        {
            int prev = i - 1;
            int next = i;
            stack.Execute(new PropertyChangeCommand<int>($"Bước {i}", prev, next, v => value = v));
        }

        Assert.Equal(150, value);
        Assert.Equal(100, stack.UndoCount);

        int undone = 0;
        while (stack.Undo())
        {
            undone++;
        }

        Assert.Equal(100, undone);
        Assert.Equal(50, value);
    }
}
