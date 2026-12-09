# T04 – Bảng quy tắc tự động KTD (layer → nguyên công)

| Layer | Nguyên công | Setup | Ghi chú |
|---|---|---|---|
| `91` | Contour Outside, cắt cuối S1 | S1 | Chừa da `OutlineSkin` (mặc định 0.2) hoặc `OutlineTabCount` tab; đúng 1 đường bao kín, sai → Error |
| `F{d}` | PocketOffset sâu d | S1 | Hốc kín (đảo lồng nhau tự nhận); dao chọn tự động |
| `B{d}` | PocketOffset sâu d từ mặt sau | S2 (G55, lật theo JobInput) | Polyline hở thò ra ngoài 91 → bậc hở `OPEN_STEP` (cắt phần ngoài, đóng bằng biên 91, nới 1×Ø dao) |
| `THR` | Contour Inside sâu T (+OvercutZ 0.3) / lỗ tròn → Drill hoặc HelixBore | S1 | Lỗ tròn: Drill nếu có mũi khoan khớp ±0.02, không thì HelixBore |
| `-C{n}` (hậu tố) | Thêm Chamfer n | `THR-C`: cả S1 và S2; `F/B-C`: cùng setup | Thiếu dao vát → Warning `NO_CHAMFER_TOOL` |
| `-FPC` (hậu tố F/B) | FinishWall + StockXY 0.1 + StockZ 0.03 | – | Hốc FPC dung sai ±0.03 |
| Tên chứa "định vị", "Ø3.4", "Ø3.2" | Khoan mồi + HelixBore dung sai chặt | S1 | 2 lỗ đầu (theo X, Y) → PinA / PinB |

**Chọn dao hốc:** Ø ≤ 2×(bán kính góc trong nhỏ nhất) và ≤ 0.8×bề rộng nhỏ nhất; lấy dao phẳng lớn nhất thỏa. Không có → Warning `NO_TOOL_FITS` + đề xuất bo góc/khấc góc (không tự sửa hình).

**Độ dày T:** `JobInput.PartThickness`; =0 → tìm chú thích `AxBxT`; không có → Error `NO_THICKNESS`.

**Cảnh báo:** `ODD_DEPTH` (độ sâu ngoài danh sách chuẩn), `DEPTH_GE_THICKNESS`, `OPEN_CONTOUR`, `NO_TOOL_FITS`, `NO_PIN`, `IGNORED_LAYER`, `MANY_PINS`.
