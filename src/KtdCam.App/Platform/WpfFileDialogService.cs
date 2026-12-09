using KtdCam.App.Services;
using Microsoft.Win32;

namespace KtdCam.App.Platform;

/// <summary>
/// Hộp thoại mở tệp DXF và chọn thư mục xuất G-code trên Windows WPF.
/// </summary>
public sealed class WpfFileDialogService : IFileDialogService
{
    public string? PickOpenDxfFile()
    {
        var dlg = new OpenFileDialog
        {
            Title = "Chọn tệp bản vẽ DXF",
            Filter = "Tệp bản vẽ DXF (*.dxf)|*.dxf|Tất cả tệp (*.*)|*.*",
            CheckFileExists = true,
        };
        return dlg.ShowDialog() == true ? dlg.FileName : null;
    }

    public string? PickExportFolder()
    {
        var dlg = new OpenFolderDialog
        {
            Title = "Chọn thư mục lưu chương trình G-code (.nc)",
        };
        return dlg.ShowDialog() == true ? dlg.FolderName : null;
    }
}
