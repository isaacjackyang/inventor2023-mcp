# dev.89 建模指南

本版沿用 398 個工具。下文省略 inventor_ 前綴。先以 status、documents、inspect 確認目標文件。切換文件、另存或重開後，重新取得 document_id 及幾何版本。長度以 mm 表示，角度以度表示。

## 用共用參數控制樣條（CAD-06）

1. 用 inspect_control_spline 取得原生基底、point_dimensions、geometry_version、fingerprint 和 user_lengths。核對各長度的名稱、原式、數值、參數鍵及 reader_keys。後者列出直接使用該參數的尺寸。
2. 在 reshape_control 啟用 native_basis、preserve_bindings、solve_bindings 和 preserve_formulas。傳回本次版本與指紋。每個 user_lengths 項目沿用 name、parameter_key 及完整的 reader_keys，將讀到的 expression 原文填入 expected_expression，以 value_mm 給定目標長度。edits 要列出全部受影響控制點的目標座標。
3. 先以 commit=false 確認 user_length_changes、dimension_changes 和 formula_edges，再以相同內容提交 commit=true。重讀後檢查原式、控制點識別和相依方向。提交不會自動存檔。

例如 SplineSpan 從 5 改為 6 時，三條原式依次為 A = SplineSpan × 2、B = A / 4 + SplineSpan / 2、C = A + B，對應距離由 10、5、15 變成 12、6、18。驅動參數的原式須為正數與 mm 單位，最多處理 16 個獨立長度和 64 個相連尺寸。讀取端跨出這條樣條、循環或目標不一致都會遭拒。此操作不修改控制點權重。

## 辨識橫孔局部切入多段內肩（CAD-26）

在 reconstruct_plan 指定 mode="turned" 讀取階梯軸 STEP，核對橫孔後用 bores 指定直徑。逐段對照 source_crossed_inner_shoulders 和 crossed_inner_shoulders 的 generator_count，分別代表來源與目標的交線數。例如偏心距 4.25 的橫孔從直徑 6 改到 5，兩道內肩可從 2、3 條變為 3、4 條。用 validate_model 檢查傳回的 recipe，再於新零件用 build_model 重建，核對體積和孔位。

橫孔軸線須垂直主軸。正負偏心皆可，偏心距須小於各段相關內半徑，且各段要保留可配對的近側圓弧。相切、切斷或分段不明時會拒絕規劃。

## 求接近零曲率的環帶界限（CAD-41）

在 body_extrema 的 bounds 啟用 tight_trims。若還要檢查壁厚，設定 analytic_walls=true 並指定 wall_pairs。檢查 min_abs_per_mm 的上下界及收斂狀態。witness.method 為 ring_radial_extent 時，trim_edge 標出取得界限的修剪邊。

例如主半徑 30、截面半徑 4 和 6 的中空彎管，內側環帶止於 89.8°。即使軸向高度在容差內幾乎碰到零曲率圓，仍可用各條圓弧的徑向偏距排除該圓。若邊界無法排除零點，或面內仍可能到達零曲率圓，會改用其他界限。此時需再檢查 ring_fallbacks 和收斂狀態。

## 分開同一頂點相接的平面開口（CAD-42）

在 mesh_partition 同時設定 infer_regions=true 和 infer_mixed_rims=true，先省略 fill_loops 預覽。查看 branch_resolution 中的 touching_rim_vertices、multi_branch_rim_vertices、search_complete 和候選數，逐圈核對 loops。分岔處的邊須能依所屬連通區域唯一配對。若可能有不同配對、同一圈自觸或修補後相交，工具會阻止輸出。

確認後維持原三角形順序、容差及選項，帶回 fingerprint 與完整的 fill_loops 編號。以 mesh_heal 再檢查各殼。此流程處理不同開口共用頂點的特例，無法修復任意自交或穿殼。

## 重現測試

在 Windows 使用 Python 3.11 以上版本。將 SERVER 替換成同一版執行檔的路徑。離線模式驗證輸入、規劃或幾何，依各腳本而定。

~~~powershell
foreach ($case in 'formula89','steps89','shoulder89','near89','mesh89') {
    python -B -X utf8 "tests/verify_$case.py" SERVER --offline
    if ($LASTEXITCODE) { throw $case }
}
~~~

可另以能載入 FreeCAD、Part 及 PythonOCC 的 Python 執行 tests/verify_steps89.py SERVER --occ，比對 STEP 體積、表面積和重心。接縫測試另以圓柱兩種接縫位置重做相同的布林切削，重讀 STEP 後比對內肩應保留的弧長。即使幾何核心判為有效，缺弧的模型仍須拒絕。原生測試需要 pywin32、Inventor 2023、英文公制零件範本 Standard (mm).ipt及閒置工作階段。先關閉工作文件，再依序執行以下指令。每次要用全新目錄，待文件數與靜默設定恢復後再進行下一項。若僅開著未修改的全新空白零件，可加上 --allow-blank。

~~~powershell
foreach ($case in 'formula89','near89','shoulder89') {
    python -B -u -X utf8 "tests/verify_$case.py" SERVER --live "target/$case/Run1"
    if ($LASTEXITCODE) { throw $case }
    python -B -X utf8 "tests/verify_$case.py" SERVER --saved "target/$case/Run1"
    if ($LASTEXITCODE) { throw $case }
}
~~~

精簡原始碼包不含原生 CAD 檔、實機紀錄或個人設定。
