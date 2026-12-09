# T18 – Viewport 2D

- `KtdCam.Viewport` (không WPF): `ViewTransform` (zoom quanh con trỏ, pan, Fit, CenterOn), `Scene/SceneBuilder` (phẳng hóa cung), `SpatialGrid` + `SelectionController` (chọn trong 5 px, Ctrl đa chọn, khung chọn), `ScenePainter` (SKPicture cache lớp tĩnh, lớp động vẽ lại mỗi khung, LOD < 0.5 px, hairline).
- `KtdCam.App/Controls/ViewportControl` = `SKElement` (CPU, không GL). Lăn chuột zoom, chuột giữa pan (nhấp đôi = Fit), chuột trái chọn / kéo khung, Ctrl đa chọn. Tọa độ chuột quy theo tỉ lệ surface/ActualWidth nên đúng ở mọi DPI.
- Màu: 91 trắng, F xanh lơ, B tím, THR đỏ; đường cắt xanh lá liền, G00 vàng nét đứt, phôi xám nét đứt, vòng dao đỏ.

## Đo (Skia CPU, bitmap 1920×1080, 300.000 đoạn, máy cloud Linux – KHÔNG phải WPF/máy văn phòng)

| Hạng mục | Kết quả |
|---|---|
| Dựng cảnh | ~270 ms |
| Dựng lưới | ~320 ms |
| Hit-test | ~0.03 ms |
| Khung đầu (ghi picture) | ~55 ms |
| Pan (trung bình, có ghi lại khi ra vùng đệm) | ~19 ms/khung ≈ 50 fps |
| Zoom (ghi lại picture) | ~35 ms |

Cần đo lại FPS thật trên máy văn phòng khi chạy bản WPF.
