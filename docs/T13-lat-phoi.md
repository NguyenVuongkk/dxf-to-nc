# T13 – Lật phôi 2 mặt (cho người vận hành)

```
 MẶT TRƯỚC (G54, O0001)                  MẶT SAU (G55, O0002) – lật quanh trục X
 Y ↑                                      Y ↑
   ┌──────────────────────┐ 160             ┌──────────────────────┐ 160
   │ ○A                   │                 │                   ○B'│   (lật cạnh trên ↔ dưới)
   │      [chi tiết]      │                 │      [chi tiết]      │
   │                   ○B │                 │ ○A'                  │
   └──────────────────────┘                 └──────────────────────┘
  O(0,0)                  220 → X          O(0,0)                  220 → X
```

- Lật quanh X: điểm (x, y) mặt trước → (x, 160 − y) mặt sau. Ví dụ (10, 20) → (10, 140).
- Lật quanh Y: (x, y) → (220 − x, y). Ví dụ (10, 20) → (210, 20).
- Gốc mặt sau (OriginMode) luôn tính trên hình ĐÃ lật: góc dưới-trái / tâm / lỗ định vị A.
- Z0 của mỗi setup là mặt trên phôi của setup đó; độ sâu layer B đo từ mặt sau.
- Sau khi lật, chiều cung và thứ tự contour được đảo để quy ước Outer CCW / Island CW không đổi,
  nên phay thuận (climb) vẫn đúng mà không phải sửa G-code.
- Luôn kiểm tra lại gốc G55 bằng lỗ định vị trước khi chạy.
