# Dữ liệu Kiểm thử Golden-File DXF Thật (T21)

Thư mục này dành cho bộ kiểm thử **T21** sau khi hoàn thành tích hợp end-to-end (**T20**).

## Cấu trúc đề xuất
- `real_ktd/*.dxf`: 3–5 tệp DXF thực tế của KTD (đã ẩn thông tin khách hàng).
- `golden/<ten_ban_ve>_O0001.nc` và `golden/<ten_ban_ve>_O0002.nc`: tệp G-code golden cho mặt trước (G54) và mặt sau (G55).
- `expectations.json`: số nguyên công, dao, độ sâu kỳ vọng do kỹ sư lập trình ghi nhận.

## Cách cập nhật tệp Golden có chủ đích
Mặc định `dotnet test tests/KtdCam.Golden.Tests` sẽ so sánh từng dòng (bỏ qua dòng bình luận ngày/giờ) và báo lỗi ngay nếu khác biệt. Khi thay đổi thuật toán có chủ đích và đã kiểm duyệt G-code trên NCViewer/CAMotics:

```bash
UPDATE_GOLDEN=1 dotnet test tests/KtdCam.Golden.Tests
```
