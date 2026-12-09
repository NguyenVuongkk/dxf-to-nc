# T20 – Nhật ký tích hợp / sửa lệch hợp đồng

| # | Chỗ lệch | Xử lý |
|---|---|---|
| 1 | `ILinker.Optimize(paths, m)` không biết loại nguyên công/đường kính dao | Thêm `LinkerContext.From(job, tools)`; `CamPipeline` tạo `Linker` theo từng job |
| 2 | AutoPlanner bỏ layer lạ khỏi `job.Geometry` → viewport không chọn được để gán thủ công | Layer lạ vẫn được đưa vào `Geometry` (kèm Issue Info `IGNORED_LAYER`) |
| 3 | Chưa có chiến lược Facing/Drill/HelixBore/Chamfer/Zigzag (T09–T12) | Pipeline báo Error `NO_STRATEGY` và chặn xuất (`CanExport=false`), không đoán |
| 4 | T03 (importer), T05 (bảng cắt), T16 (Sim), T17 (UI), T19 (ProjectIO) còn là project rỗng | Pipeline dùng interface; test dùng `DxfImportResult` dựng tay; Sim tùy chọn (`ISimulator?`) |

Luồng: `CamPipeline.Plan` → `Generate` (SetupTransform → Strategy → Linker → Post O0001/G54, O0002/G55 → Validator → Sim). Thủ công: `ManualPlanner.Assign/Remove` rồi `Generate` lại.
