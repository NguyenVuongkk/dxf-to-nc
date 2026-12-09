using System.Text.Json;
using System.Text.Json.Serialization;
using KtdCam.Core.Abstractions;
using KtdCam.Core.Model;

namespace KtdCam.ProjectIO;

/// <summary>
/// IProjectStore lưu dự án .ktdcam dạng JSON (UTF-8, thụt dòng, enum dạng chữ). StrategyParams đa hình qua trường "$type".
/// Ghi qua tệp tạm rồi thay thế nên không bao giờ để lại file nửa chừng; SchemaVersion lớn hơn bản này bị từ chối kèm thông báo tiếng Việt.
/// </summary>
public sealed class JsonProjectStore : IProjectStore
{
    public const int CurrentSchemaVersion = 1;

    private static readonly JsonSerializerOptions Inner = Build(null);
    private static readonly JsonSerializerOptions Outer = Build(new StrategyParamsConverter());

    private static JsonSerializerOptions Build(JsonConverter? extra)
    {
        var o = new JsonSerializerOptions { WriteIndented = true, PropertyNameCaseInsensitive = true, IncludeFields = false };
        o.Converters.Add(new JsonStringEnumConverter());
        if (extra != null) o.Converters.Add(extra);
        return o;
    }

    public void Save(string path, CamProject p)
    {
        string full = Path.GetFullPath(path);
        Directory.CreateDirectory(Path.GetDirectoryName(full)!);
        string tmp = full + ".tmp";
        File.WriteAllText(tmp, JsonSerializer.Serialize(p, Outer));
        File.Move(tmp, full, overwrite: true);
    }

    public CamProject Load(string path)
    {
        string json = File.ReadAllText(path);
        try
        {
            using (var doc = JsonDocument.Parse(json))
            {
                if (doc.RootElement.ValueKind == JsonValueKind.Object && doc.RootElement.TryGetProperty("SchemaVersion", out var v)
                    && v.TryGetInt32(out int ver) && ver > CurrentSchemaVersion)
                    throw new InvalidDataException($"Dự án có SchemaVersion {ver} mới hơn phiên bản phần mềm này (hỗ trợ tới {CurrentSchemaVersion}). Hãy cập nhật KTD-CAM.");
            }
            return JsonSerializer.Deserialize<CamProject>(json, Outer) ?? throw new InvalidDataException("Tệp dự án rỗng.");
        }
        catch (JsonException ex)
        {
            throw new InvalidDataException($"Tệp dự án hỏng tại dòng {(ex.LineNumber ?? 0) + 1}: {ex.Message}", ex);
        }
    }

    private sealed class StrategyParamsConverter : JsonConverter<StrategyParams>
    {
        private static readonly Dictionary<string, Type> Types = new()
        {
            ["Contour"] = typeof(ContourParams), ["Pocket"] = typeof(PocketParams), ["Drill"] = typeof(DrillParams),
            ["Facing"] = typeof(FacingParams), ["Chamfer"] = typeof(ChamferParams),
        };

        public override StrategyParams? Read(ref Utf8JsonReader reader, Type typeToConvert, JsonSerializerOptions options)
        {
            using var doc = JsonDocument.ParseValue(ref reader);
            var root = doc.RootElement;
            if (!root.TryGetProperty("$type", out var t) || t.GetString() is not { } name || !Types.TryGetValue(name, out var type))
                throw new JsonException("Thiếu hoặc sai trường \"$type\" của StrategyParams.");
            return (StrategyParams?)root.Deserialize(type, Inner);
        }

        public override void Write(Utf8JsonWriter writer, StrategyParams value, JsonSerializerOptions options)
        {
            string name = Types.First(kv => kv.Value == value.GetType()).Key;
            writer.WriteStartObject();
            writer.WriteString("$type", name);
            using var doc = JsonSerializer.SerializeToDocument(value, value.GetType(), Inner);
            foreach (var prop in doc.RootElement.EnumerateObject()) prop.WriteTo(writer);
            writer.WriteEndObject();
        }
    }
}
