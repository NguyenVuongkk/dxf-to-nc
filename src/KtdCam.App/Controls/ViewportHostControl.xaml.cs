using System.Windows;
using System.Windows.Controls;
using KtdCam.Core.Geometry;

namespace KtdCam.App.Controls;

/// <summary>
/// Khung chứa ViewportControl 2D (T18). Khi T18 sẵn sàng, gắn control SkiaSharp vào ViewportSlot.
/// </summary>
public partial class ViewportHostControl : UserControl
{
    public ViewportHostControl()
    {
        InitializeComponent();
    }

    public void AttachViewport(UIElement viewportControl)
    {
        ViewportSlot.Content = viewportControl;
        PlaceholderBanner.Visibility = Visibility.Collapsed;
    }

    public void ZoomTo(Point2D coordinate)
    {
        FocusCoordText.Text = $"Tọa độ đang phóng: X={coordinate.X:0.###}, Y={coordinate.Y:0.###}";
    }
}
