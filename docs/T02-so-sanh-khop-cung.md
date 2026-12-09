# T02 – So sánh số đoạn trước/sau khớp cung

Làm phẳng với `Tol.Flatten = 0.002`, khớp lại với `Tol.ArcFit = 0.005` (số liệu từ test `GeometryTests`).

| Hình | Trước (điểm / đoạn nhỏ) | Sau khớp |
|---|---|---|
| Cung R10, 0→90° | 41 điểm (40 đoạn) | 1 cung, ΔR < 0.001 |
| Chữ nhật 100×60 bo R3 | 93 điểm (92 đoạn) | 8 đoạn: 4 Line + 4 Arc |
| Đường tròn R25 nhiễu ±0.001 | 10001 điểm | 2 cung (mỗi cung ≤ 180°) |
| Elip 30×20 | 721 điểm | 20 đoạn (Line/Arc/biarc), lệch lớn nhất 0.0049 |

Ghi chú thuật toán: Kasa + Gauss-Newton (`FitCircle`); tham lam chọn Line/Arc dài nhất; mỗi cung ≤ 180°, R ≤ 5000;
dây cung giữa 2 điểm cũng phải lệch ≤ tol (tránh nhận nhầm góc nhọn thành cung); biarc dùng khi 1 cung không bao nổi
và đường cong không phải 1 đường tròn.
