# Báo cáo Công việc & Tài liệu Bàn giao Audit cho Claude (KTD-CAM 2.5D)

Tài liệu này tổng hợp toàn bộ mã nguồn, kiến trúc, kết quả kiểm thử và các điểm kỹ thuật cần **Claude (`claude opus 5.5`)** kiểm định an toàn (audit), nâng cấp và tổng hợp trên repository `NguyenVuongkk/dxf-to-nc` (nhánh `main`).

---

## 1. Tổng quan trạng thái hiện tại trên `main`

- **Công nghệ**: `.NET 10 LTS` (`net10.0` cho thư viện lõi, `net10.0-windows10.0.19041.0` cho WPF App), Central Package Management (`Directory.Packages.props`), `<Nullable>enable</Nullable>`, `<ImplicitUsings>enable</ImplicitUsings>`, `<TreatWarningsAsErrors>true</TreatWarningsAsErrors>`.
- **Gói NuGet đã khóa đúng hợp đồng**:
  - `netDxf.netstandard 3.0.1`
  - `Clipper2 2.0.0`
  - `CommunityToolkit.Mvvm 8.4.2`
  - `SkiaSharp.Views.WPF 4.159.0` (chỉ dùng `SKElement`, không dùng `SKGLElement`)
  - `Microsoft.Extensions.DependencyInjection 10.0.16`, `Microsoft.Extensions.Hosting 10.0.16`
  - `xunit 2.9.3`, `xunit.runner.visualstudio 3.1.5`, `Microsoft.NET.Test.Sdk 18.13.0`
- **Kết quả build & test đã xác minh**:
  - `dotnet build KtdCam.sln`: **21/21 project thành công, 0 Warning, 0 Error**.
  - `dotnet test KtdCam.sln`: **70/70 test xanh** trên toàn bộ 11 test project (0 lỗi, 0 bỏ qua).
  - `dotnet publish src/KtdCam.App/KtdCam.App.csproj -c Release -r win-x64 --self-contained true`: xuất ra **duy nhất 1 tệp `KtdCam.exe` (75,4 MB)**, không bật `PublishTrimmed`/`PublishAot`.

---

## 2. Tuân thủ HỢP ĐỒNG CHUNG KTD-CAM v1

Toàn bộ các kiểu trong `KtdCam.Core.Geometry`, `KtdCam.Core.Model`, `KtdCam.Core.Toolpaths`, `KtdCam.Core.Abstractions` giữ nguyên chữ ký hợp đồng gốc:
- `src/KtdCam.Core/Geometry/GeometryTypes.cs`
- `src/KtdCam.Core/Model/DomainModels.cs`
- `src/KtdCam.Core/Model/ExtendedModels.cs` (`ToolLibrary`, `RuleSet`, `CamProject`)
- `src/KtdCam.Core/Toolpaths/ToolpathTypes.cs`
- `src/KtdCam.Core/Abstractions/Interfaces.cs`

### Các bổ sung nhỏ không làm gãy chữ ký hợp đồng (ghi nhận để Claude nắm rõ)
1. Gắn thuộc tính `[JsonPolymorphic]` và `[JsonDerivedType]` lên `abstract record StrategyParams` trong `src/KtdCam.Core/Model/DomainModels.cs` theo đúng yêu cầu của T19.
2. Định nghĩa khung `RuleSet` (với `RuleSet.CreateDefault()`) trong `src/KtdCam.Core/Model/ExtendedModels.cs` để `IAutoPlanner` biên dịch sạch từ T01 và dùng được ở T04.
3. Trong `src/KtdCam.App/KtdCam.App.csproj`, thêm target `RemoveStrayPdbsAfterPublish` ở cấu hình `Release` để dọn tệp `libSkiaSharp.pdb` (97 MB) mà gói `SkiaSharp.Views.WPF 4.159.0` tự copy ra thư mục publish.
4. `KtdCam.Core` không tham chiếu bất kỳ gói WPF/SkiaSharp nào (được kiểm tự động bởi `CoreContractSmokeTests`).

---

## 3. Danh sách công việc thuộc phần `gemini 4 neon` (12 tác vụ — đã hoàn thiện & có test)

Claude chỉ cần kiểm tra sự tương thích hợp đồng với các module dưới đây (không cần viết lại trừ khi phát hiện bug):

| Mã | Tên | Các file đã tạo | Test đã pass |
|---|---|---|---|
| **T01** | Khung solution + Hợp đồng | `KtdCam.sln`, `Directory.Build.props`, `Directory.Packages.props`, `.editorconfig`, `.gitignore`, `README.md`, `src/KtdCam.Core/*` | `tests/KtdCam.Core.Tests/CoreContractSmokeTests.cs` (3 tests) + smoke tests |
| **T03** | Import DXF + nối chuỗi + lọc 91 | `src/KtdCam.Dxf/NetDxfImporter.cs`, `SegmentChainer.cs`, `Outline91Filter.cs`, `DxfGeometryHelper.cs` | `tests/KtdCam.Dxf.Tests/NetDxfImporterTests.cs` (5 tests: DXF 220×160 tại (-720,110), 4 Line+4 Arc, bulge, 3 Circle Ø3.4, lọc 5 chú giải `LEGEND_FILTERED=5`, khe hở 0.005 vs 0.01 `OPEN_CHAIN`, gộp 2 nửa cung thành Circle, lỗi R12, lỗi `$INSUNITS≠4`, bùng nổ `INSERT`) |
| **T05** | Dao / Vật liệu / Máy | `src/KtdCam.Tooling/MaterialModels.cs`, `CuttingDataCalculator.cs`, `DefaultToolingData.cs`, `ToolingConfigStore.cs`, `Defaults/{tools,materials,machine}.json` | `tests/KtdCam.Tooling.Tests/ToolingTests.cs` (4 tests: A6061 Ø6 z=3 Vc=200 fz=0.04 MaxRpm=10000 → S=10000 F=1200, round-trip JSON, báo lỗi dòng JSON hỏng) |
| **T09** | Pocket Zig-Zag | `src/KtdCam.Kernel/Strategies/PocketZigzagStrategy.cs` | `tests/KtdCam.Kernel.Tests/PocketZigzagTests.cs` (1 test: 100×60 đảo Ø20, Ø6 50%, góc 0°, tách nhánh qua đảo, né ≥ Ø26, nhấc dao ≤ 4/lớp) |
| **T10** | Khoan G81/G83 + Phay lỗ xoắn | `src/KtdCam.Kernel/Strategies/HoleOrdering.cs`, `DrillStrategy.cs`, `HelixBoreStrategy.cs` | `tests/KtdCam.Kernel.Tests/DrillAndHelixTests.cs` (5 tests: 3 lỗ đường ngắn nhất, 2000 lỗ < 1s, G83 Q=1.5 sâu 6, bù mũi khoan lỗ thủng, lỗ Ø5 dao Ø3 → R1 CCW không vượt đáy) |
| **T11** | Facing | `src/KtdCam.Kernel/Strategies/FacingStrategy.cs` | `tests/KtdCam.Kernel.Tests/FacingTests.cs` (2 tests: 220×160 margin 5 Ø50 70% → 7 hàng, vượt biên ≥ 25mm, Z cuối = −FaceAllowance, OneWay) |
| **T12** | Chamfer | `src/KtdCam.Kernel/Strategies/ChamferStrategy.cs` | `tests/KtdCam.Kernel.Tests/ChamferTests.cs` (3 tests: lỗ Ø5 C0.5 dao 90° Ø6 TipOffset 0.3 → Z−0.8 & R=2.2, báo lỗi lỗ quá nhỏ, vát biên dạng hốc) |
| **T16** | Backplot & Thời gian | `src/KtdCam.Sim/SimulationModels.cs`, `MotionKinematics.cs`, `DrillCycleExpander.cs`, `Simulator.cs` | `tests/KtdCam.Sim.Tests/SimulatorTests.cs` (5 tests: 100mm F600 a=500 → 10.02s, ×10 chi tiết, rời rạc cung/helix, bung G83, thời gian thay dao) |
| **T17** | UI WPF MVVM 3 vùng | `src/KtdCam.App/MainWindow.xaml(.cs)`, `App.xaml(.cs)`, `Views/PropertyPanelTemplates.xaml`, `Controls/ViewportHostControl.xaml(.cs)`, `ViewModels/{MainViewModel,TreeNodeViewModels,PropertyPanelViewModels}.cs`, `Services/{ICamWorkflowService,FakeCamWorkflowService}.cs`, `Platform/WpfFileDialogService.cs`, `Resources/Resources(.vi).resx`, `UiStrings.cs` | `tests/KtdCam.App.Tests/MainViewModelTests.cs` (5 tests headless: cây 2 setup G54/G55, đổi DataTemplate theo OpKind, bấm Issue → zoom, Undo/Redo, hủy async) |
| **T19** | Lưu/Mở `.ktdcam` & Undo | `src/KtdCam.ProjectIO/DxfHasher.cs`, `JsonProjectStore.cs`, `UndoStack.cs` | `tests/KtdCam.ProjectIO.Tests/ProjectIoTests.cs` (4 tests: round-trip đa hình, cảnh báo đổi hash DXF, migrate v0 & chặn v99, UndoStack merge + giới hạn 100) |
| **T21** | Khung Golden-file DXF thật | `tests/KtdCam.Golden.Tests/GoldenFileComparer.cs`, `ToolpathDimensionVerifier.cs`, `GoldenHarnessTests.cs`, `tests/data/README.md` | `tests/KtdCam.Golden.Tests/GoldenHarnessTests.cs` (2 tests: lọc dòng ngày/giờ, chạy full workflow B3.0 + lọc chú giải + F0.682 + G54/G55 + đo lại hốc F0.5 ±0.01 mm) |
| **T22** | Đóng gói `.exe` đơn | `src/KtdCam.App/KtdCam.App.csproj`, `scripts/publish.ps1`, `scripts/pack-velopack.ps1`, `docs/PACKAGING.md` | Đã chạy thực tế `dotnet publish` → đúng 1 tệp `KtdCam.exe` (75,4 MB) |

---

## 4. Danh sách 10 tác vụ thuộc phần `claude opus 5.5` (đã dựng baseline — CẦN CLAUDE AUDIT & NÂNG CẤP)

Tôi đã dựng sẵn bản cài đặt chạy được và đạt toàn bộ test nghiệm thu cơ bản để giải phóng pipeline end-to-end. Dưới đây là **các điểm hạn chế đã biết và hạng mục ưu tiên** mà Claude cần rà soát kỹ nhất (ưu tiên các mục có cờ ⚠ an toàn máy và ★ độ khó cao):

### 4.1. [T15 ★⚠] Post-Processor Fanuc & Validator
- **File**: `src/KtdCam.Post/FanucFormatter.cs`, `FanucPost.cs`, `FanucValidator.cs` | **Test**: `tests/KtdCam.Post.Tests/FanucPostAndValidatorTests.cs` (4 tests)
- **Đã đạt**: Khớp từng ký tự golden T07; dấu chấm bắt buộc trên `X Y Z I J R Q F`; không `-0.`; R âm > 180°; cung 360° ép I/J; guard PS0020 tách G01 nếu `|R_start - R_end| > 0.002`; header/footer chuẩn Fanuc (`G90` trước `M30`, CRLF, ASCII); Validator kiểm dấu chấm, PS0020, G43 sau M06, F>0, MaxRpm, G00 Z âm.
- **Điểm cần Claude audit & nâng cấp**:
  1. Kiểm tra kỹ trạng thái modal sau `G80` (đảm bảo lệnh chuyển động tiếp theo luôn ghi lại `G00`/`G01` tường minh).
  2. Chế độ bù dao máy (`PostOptions.UseCutterComp = true` → `G41`/`G42 Dxx` và `G40` hủy bù an toàn khi ra dao) hiện chưa phát sinh mã `G41/G42`.
  3. Trong `FanucValidator`: kiểm tra thêm `F <= MachineConfig.MaxFeed`, kiểm tra đúng cặp `Txx` ↔ `Hxx`, phát hiện `G00` nguy hiểm khi đang ở chế độ `G91` (ngoài dòng `G28`), và kiểm tra `Q > 0` cho `G83`/`G73`.
  4. Kiểm tra hành vi thay dao lần 2 khi tọa độ `XY` đầu của dao mới trùng với tọa độ cuối của dao cũ (vẫn phải xuất đầy đủ `G00 G90 G54/G55 X.. Y..`).

### 4.2. [T13 ★⚠] Gá 2 mặt / Lật phôi / Gốc phôi G54-G55
- **File**: `src/KtdCam.Planning/SetupTransform.cs` | **Test**: `tests/KtdCam.Planning.Tests/SetupTransformTests.cs` (3 tests)
- **Đã đạt**: `(10,20)` trên 220×160 lật X → `(10,140)`; mirror đảo `Ccw` mọi cung và đảo thứ tự contour kín để giữ `Outer CCW / Island CW`; khứ hồi `ToSetup ∘ Inverse = đồng nhất (≤ 1e-9)`; có sơ đồ ASCII hướng dẫn lật phôi.
- **Điểm cần Claude audit & nâng cấp**:
  1. Kiểm tra kỹ `OriginMode.LocatingPin` trên Setup 2 khi `PinA` không nằm đối xứng qua trục lật: xác minh tọa độ `PinA` và `PinB` sau lật có khớp thực tế gá chốt định vị trên đồ gá KTD hay cần dùng cặp `(PinA, PinB)` để tính trục chuẩn.
  2. Xác minh nhất quán `Arc` có tâm `Center` trên mọi biên dạng phức tạp (hốc có cung lõm + cung lồi xen kẽ) sau khi vừa `Mirror` vừa `Reverse`.

### 4.3. [T14 ★⚠] Linking & Tối ưu nhấc dao
- **File**: `src/KtdCam.Planning/Linker.cs` | **Test**: `tests/KtdCam.Planning.Tests/LinkerTests.cs` (1 test: giảm rapid ≥ 20% + bất biến an toàn Rapid Z)
- **Đã đạt**: Phân hạng `Facing → Pocket (dao lớn→nhỏ) → Drill/HelixBore → Contour → Chamfer → 91 cuối`; gom theo dao + Nearest-Neighbour + 2-opt; giữ `RetractZ` giữa các vùng cùng dao; ép mọi `Rapid` có `Z ≥ RetractZ` (tự chuyển `G00 Z < RetractZ` thành `G00 RetractZ` + `G01`).
- **Điểm cần Claude audit & nâng cấp**:
  1. Khi 2 vùng cắt nằm cùng độ sâu trong cùng 1 nguyên công/dao và đường nối nằm hoàn toàn trong vùng đã cắt, cho phép nối trực tiếp bằng `G01` ở độ sâu Z hiện tại (hiện mới tối ưu xuống `RetractZ`).
  2. Kiểm tra kỹ trường hợp `Toolpath` có chứa `DrillCycle` xen kẽ với `Move` (đảm bảo `InitialZ` và `RPlane` luôn ≥ `RetractZ` khi chuyển giữa các nguyên công).

### 4.4. [T07 ★⚠] Contour (Phay biên dạng)
- **File**: `src/KtdCam.Kernel/Strategies/ContourStrategy.cs` | **Test**: `tests/KtdCam.Kernel.Tests/ContourStrategyTests.cs` (2 tests)
- **Đã đạt**: Offset giải tích chính xác cho hình tròn & đa giác bo G1 (khớp chính xác 15 Move của ví dụ T07) + fallback `IGeometryKernel`; `Outside CW / Inside CCW` cho `Climb`; lead-in/out tiếp tuyến phía vật liệu bỏ đi; tabs trên cạnh thẳng; `OvercutZ` cho THR; `FinishPass`.
- **Điểm cần Claude audit & nâng cấp**:
  1. Kiểm tra va chạm lead-in/out hiện mới kiểm `safeInsideRegions` cho `ContourSide.Inside`; cần bổ sung kiểm tra va chạm với **các biên dạng khác** khi cắt `Outside` (đặc biệt khi 2 chi tiết hoặc thành hốc gần nhau).
  2. Khi chuyển lớp Z trên contour kín, hiện đang hạ thẳng `G01 FeedZ` tại `leadInStart`; nên nâng cấp tùy chọn hạ **ramp nghiêng** dọc cung vào dao hoặc đoạn thẳng để bảo vệ mũi dao khi cắt nhôm A6061/Durostone.
  3. Kiểm tra bố trí Tabs khi contour có ít cạnh thẳng hơn `TabCount` (cho phép đặt nhiều tab phân bố đều trên 1 cạnh thẳng dài).

### 4.5. [T08 ★] Pocket Offset đồng tâm có đảo
- **File**: `src/KtdCam.Kernel/Strategies/PocketOffsetStrategy.cs` | **Test**: `tests/KtdCam.Kernel.Tests/PocketOffsetStrategyTests.cs` (2 tests)
- **Đã đạt**: `R0` → `Rk` tới rỗng; cây lồng nhau nhiều nhánh (chữ U tách 2 cây, không G01 cắt qua thành); xuất từ trong ra ngoài; nối vòng `k → k-1` bằng `ClipOpen`; vào dao Helix → Ramp → Plunge (+ Warning); kiểm tra `REST_MATERIAL` > 0.5%; xuất SVG.
- **Điểm cần Claude audit & nâng cấp**:
  1. Kiểm tra ca hình học khó: hốc có **nhiều đảo sát nhau** (khoảng hở giữa 2 đảo nhỏ hơn `2×Stepover` dễ tạo vùng sót cục bộ giữa 2 đảo mà phép `Offset(R0, +R)` chưa phản ánh hết nếu không union toàn bộ các quỹ đạo `Rk`).
  2. Kiểm tra kỹ `TryComputeSafeHelixCenter`: hiện lấy tâm bbox của vùng lá (nếu vùng lá hình lưỡi liềm / không lồi thì tâm bbox có thể rơi ra ngoài vùng lá → nên dùng điểm cực đại nội tiếp / pole of inaccessibility hoặc điểm giữa của `Offset(leaf, -r)`).
  3. Kiểm tra không vượt chiều dài me cắt `Tool.FluteLength` khi `Depth > Tool.FluteLength`.

### 4.6. [T06 ★] Kernel Offset Clipper2
- **File**: `src/KtdCam.Kernel/Clipper2Kernel.cs` | **Test**: `tests/KtdCam.Kernel.Tests/Clipper2KernelTests.cs` (6 tests, gồm ca #1122)
- **Đã đạt**: `Clipper2 2.0.0`, scale 10000, `JoinType.Round`, `EndType.Polygon`, `FillRule.EvenOdd`, lớp bảo vệ diện tích `ExecuteRawDifferenceWithGuard` (tái hiện và cứu được ca #1122), khớp lại cung bằng `ArcFitter.FitArcs`.
- **Điểm cần Claude audit & nâng cấp**:
  1. **Thread-safety**: `Clipper2Kernel` hiện có trường `_lastIssues` (`List<Issue>`) bị mutate trong `Boolean(...)`, trong khi `Clipper2Kernel` được đăng ký `Singleton` trong DI (`App.xaml.cs`) — cần bỏ mutable instance state theo đúng nguyên tắc hợp đồng (hoặc dùng `AsyncLocal`/trả kết quả qua overload riêng không lưu state trong singleton).
  2. Stress-test thêm phép `Difference` / `Offset` trên đa giác tự cắt, đảo chạm biên và các ca góc nhọn cực hẹp.

### 4.7. [T02 ★] Hình học + Làm phẳng cung + Khớp cung/Biarc
- **File**: `src/KtdCam.Core/Geometry/GeometryOps.cs`, `ArcFitter.cs` | **Test**: `tests/KtdCam.Core.Tests/GeometryAndArcFitTests.cs` (6 tests)
- **Đã đạt**: Vector ops, bulge ↔ arc, diện tích có dấu chính xác có tính hình viên phân cung tròn, `Flatten`, `MirrorAboutX/Y`, `FilletPoly`, `MinInternalCornerRadius`, `FitCircleKasa` (10.000 điểm nhiễu 0.001 → ΔR < 0.002), `FitArcs` (R10 0→90° → 1 cung; 100×60 R3 → 4 Line + 4 Arc), có sẵn `FitBiarc`.
- **Điểm cần Claude audit & nâng cấp**:
  1. `FitBiarc` đã viết nhưng chưa được tự động gọi làm fallback trong `FitSmoothChain` khi Kasa fit không nối trơn tiếp tuyến (G1) giữa 2 cung/đoạn liên tiếp trên đường cong tự do (Ellipse/Spline).
  2. Kiểm tra độ ổn định số học khi `ExtendArc` gặp cung rất nhỏ (R < 0.5 mm) hoặc cung rất lớn gần `MaxArcRadius` (5000 mm).

### 4.8. [T04 ★] Quy tắc tự động KTD
- **File**: `src/KtdCam.Rules/KtdAutoPlanner.cs` | **Test**: `tests/KtdCam.Rules.Tests/KtdAutoPlannerTests.cs` (2 tests)
- **Đã đạt**: Regex `F/B/THR/-C`, chọn dao Ø2 cho hốc R1, nhận diện `OPEN_STEP` B3.0 trên S2, cảnh báo `ODD_DEPTH` cho F0.682, `THR-C0.5` tạo HelixBore + 2 Chamfer (S1 & S2), đọc độ dày từ Text `"220x160x5.0"`, cảnh báo góc vuông đề xuất `square_notches` không tự sửa hình.
- **Điểm cần Claude audit & nâng cấp**:
  1. `BuildOpenStepRegionContour` (BẪY 2) hiện đóng vùng bậc hở bằng hình chữ nhật lấy từ bbox của nét mở + biên `91`; cần nâng cấp thành thuật toán cắt/đóng đa giác chính xác bằng `IGeometryKernel` cho các bậc hở hình chữ L, có góc vát 45° hoặc nhiều đoạn gấp khúc.
  2. Bổ sung rule nhóm nhiều hốc/lỗ cùng độ sâu & cùng dao để tối ưu số lượng `Operation`, và tách rõ `RuleSet` đọc/ghi JSON trong `%APPDATA%\KtdCam\rules.json` (tương tự `ToolingConfigStore`).
  3. Kiểm tra chặt nhận diện hốc FPC (dung sai ±0.03, sâu +0.03/0) khi có quy ước đặt tên layer/chú thích riêng từ bản vẽ thật của KTD.

### 4.9. [T18 ★] Viewport 2D SkiaSharp & [T20 ★] Tích hợp End-to-End UI
- **File**: `src/KtdCam.App/ViewModels/ViewportCore.cs`, `Controls/ViewportControl.xaml(.cs)`, `Services/CamPipelineService.cs`, `App.xaml.cs`, `MainWindow.xaml(.cs)` | **Test**: `tests/KtdCam.App.Tests/ViewportTests.cs` (3 tests, 300k đoạn > 30 fps) & `EndToEndIntegrationTests.cs` (1 full pipeline test)
- **Điểm cần Claude audit & nâng cấp**:
  1. **Tối ưu Pan trên `SKPicture`**: hiện `ViewportControl` gọi `InvalidateStaticCache()` mỗi sự kiện `MouseMove` khi pan/zoom; nếu record `SKPicture` trong hệ tọa độ thế giới và áp `canvas.Translate/Scale` khi vẽ thì pan sẽ đạt 60–120 fps thực tế trên Windows với 300k đoạn mà không cần re-record `SKPicture` mỗi frame!
  2. **UI Backplot & Manual Mode (T17/T18/T20)**: bổ sung thanh điều khiển Backplot (Slider + Play/Pause gọi `Simulator.Build(...)` cập nhật `ViewportControl.SetToolPosition`), nút Lưu/Mở `.ktdcam` + Undo/Redo trên Toolbar, và thao tác **chọn hình trong Viewport → gán nguyên công thủ công → gọi `CamPipelineService.RegenerateToolpaths`**.
  3. Chuyển Setup đang hiển thị trong Viewport (nút chuyển xem **MẶT TRƯỚC G54** / **MẶT SAU G55** để đối chiếu hình học sau lật với toolpath).

---

## 5. Gợi ý Prompt để gửi trực tiếp cho Claude Audit & Tổng hợp

Bạn có thể copy đoạn sau gửi cho Claude (kèm quyền đọc repo `NguyenVuongkk/dxf-to-nc`):

```text
Hãy đọc tệp `docs/CLAUDE_AUDIT_HANDOFF.md` và mã nguồn nhánh `main` của repo `NguyenVuongkk/dxf-to-nc`.
Nhiệm vụ của bạn:
1. Audit kỹ độ an toàn máy CNC và các edge-case của 10 tác vụ ★/⚠ (T02, T04, T06, T07, T08, T13, T14, T15, T18, T20) theo đúng HỢP ĐỒNG CHUNG KTD-CAM v1 (không tự đổi chữ ký interface trong `KtdCam.Core`).
2. Ưu tiên sửa trước các điểm đã liệt kê ở mục 4 (đặc biệt: thread-safety ở Clipper2Kernel, audit FanucPost/FanucValidator, lead-in collision & ramp Z ở ContourStrategy, pole-of-inaccessibility Helix & rest material ở PocketOffsetStrategy, cắt đa giác thật cho BẪY 2 B3.0 ở KtdAutoPlanner, tối ưu pan SKPicture không re-record + UI Backplot/Manual mode).
3. Viết thêm unit test số cụ thể cho từng lỗi/edge-case phát hiện được.
4. Đảm bảo `dotnet build KtdCam.sln` đạt 0 Warning/0 Error và `dotnet test KtdCam.sln` xanh 100%, rồi tổng hợp báo cáo những gì đã sửa/nâng cấp.
```
