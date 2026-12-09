using System.Text.Encodings.Web;
using System.Text.Json;
using System.Text.Json.Serialization;
using KtdCam.Core.Model;

namespace KtdCam.Tooling;

public sealed record ConfigLoadResult<T>(T? Value, IReadOnlyList<Issue> Issues)
{
    public bool IsSuccess => Value is not null && !Issues.Any(i => i.Severity == Severity.Error);
}

/// <summary>
/// Quản lý đọc/ghi JSON cấu hình dao, vật liệu và máy tại %APPDATA%\KtdCam\ (tự tạo mặc định nếu thiếu).
/// </summary>
public sealed class ToolingConfigStore
{
    public const string ToolsFileName = "tools.json";
    public const string MaterialsFileName = "materials.json";
    public const string MachineFileName = "machine.json";

    private static readonly JsonSerializerOptions JsonOptions = new()
    {
        WriteIndented = true,
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        PropertyNameCaseInsensitive = true,
        ReadCommentHandling = JsonCommentHandling.Skip,
        AllowTrailingCommas = true,
        Encoder = JavaScriptEncoder.UnsafeRelaxedJsonEscaping,
        Converters = { new JsonStringEnumConverter() },
    };

    public string ConfigDirectory { get; }

    public ToolingConfigStore(string? configDirectory = null)
    {
        if (!string.IsNullOrWhiteSpace(configDirectory))
        {
            ConfigDirectory = configDirectory;
        }
        else
        {
            string appData = Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData);
            ConfigDirectory = string.IsNullOrWhiteSpace(appData)
                ? Path.Combine(AppContext.BaseDirectory, "KtdCamConfig")
                : Path.Combine(appData, "KtdCam");
        }
    }

    public ConfigLoadResult<ToolLibrary> LoadOrCreateTools() =>
        LoadOrCreate(Path.Combine(ConfigDirectory, ToolsFileName), DefaultToolingData.CreateDefaultToolLibrary);

    public ConfigLoadResult<MaterialTable> LoadOrCreateMaterials() =>
        LoadOrCreate(Path.Combine(ConfigDirectory, MaterialsFileName), DefaultToolingData.CreateDefaultMaterialTable);

    public ConfigLoadResult<MachineConfig> LoadOrCreateMachine() =>
        LoadOrCreate(Path.Combine(ConfigDirectory, MachineFileName), DefaultToolingData.CreateDefaultMachineConfig);

    public void SaveTools(ToolLibrary library) =>
        Save(Path.Combine(ConfigDirectory, ToolsFileName), library);

    public void SaveMaterials(MaterialTable table) =>
        Save(Path.Combine(ConfigDirectory, MaterialsFileName), table);

    public void SaveMachine(MachineConfig config) =>
        Save(Path.Combine(ConfigDirectory, MachineFileName), config);

    public ConfigLoadResult<T> LoadFromFile<T>(string path) where T : class
    {
        if (!File.Exists(path))
        {
            return new ConfigLoadResult<T>(null,
            [
                new Issue(Severity.Error, "CONFIG_FILE_MISSING",
                    $"Không tìm thấy tệp cấu hình: {path}", SourceId: path),
            ]);
        }

        string json = File.ReadAllText(path);
        return Deserialize<T>(json, path);
    }

    public static ConfigLoadResult<T> Deserialize<T>(string json, string sourceName) where T : class
    {
        try
        {
            var value = JsonSerializer.Deserialize<T>(json, JsonOptions);
            if (value is null)
            {
                return new ConfigLoadResult<T>(null,
                [
                    new Issue(Severity.Error, "CONFIG_JSON_EMPTY",
                        $"Tệp JSON '{sourceName}' rỗng hoặc không hợp lệ.", SourceId: sourceName),
                ]);
            }

            return new ConfigLoadResult<T>(value, []);
        }
        catch (JsonException ex)
        {
            long line = (ex.LineNumber ?? 0) + 1;
            long col = (ex.BytePositionInLine ?? 0) + 1;
            return new ConfigLoadResult<T>(null,
            [
                new Issue(Severity.Error, "CONFIG_JSON_SYNTAX",
                    $"Lỗi cú pháp JSON tại tệp '{Path.GetFileName(sourceName)}', dòng {line}, cột {col}: {ex.Message}",
                    SourceId: sourceName),
            ]);
        }
    }

    public static string Serialize<T>(T value) =>
        JsonSerializer.Serialize(value, JsonOptions);

    private ConfigLoadResult<T> LoadOrCreate<T>(string path, Func<T> defaultFactory) where T : class
    {
        if (!File.Exists(path))
        {
            var created = defaultFactory();
            Save(path, created);
            return new ConfigLoadResult<T>(created,
            [
                new Issue(Severity.Info, "CONFIG_CREATED_DEFAULT",
                    $"Đã tạo tệp cấu hình mặc định tại '{path}'.", SourceId: path),
            ]);
        }

        return LoadFromFile<T>(path);
    }

    private static void Save<T>(string path, T value)
    {
        string? dir = Path.GetDirectoryName(path);
        if (!string.IsNullOrWhiteSpace(dir))
        {
            Directory.CreateDirectory(dir);
        }

        File.WriteAllText(path, Serialize(value));
    }
}
