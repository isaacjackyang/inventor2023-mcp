# dev.88 建模指南

本版沿用 398 個工具。以下名稱省略 inventor_ 前綴。先用 status、documents 和 inspect 讀取作用中文件，使用當次的 document_id。重新開啟、另存或切換文件後重新取得識別與幾何版本。長度以 mm 表示。預演後應比對實際影響的物件，再以相同輸入提交。以下操作不代替存檔。

## 讓控制點沿用尺寸公式（CAD-06）

用 inspect_control_spline 讀取原生基底與 point_dimensions。把同一條樣條上所有相依點的目標座標一起交給 reshape_control。沿用當次的 geometry_version、fingerprint，並啟用 native_basis、preserve_bindings、solve_bindings 和 preserve_formulas。先以 commit=false 核對，再提交。

例如三個點的距離依序為 A、A / 2、A + A / 2。若把 A 從 10 改為 12，另外兩點也要指定對應 6 和 18 的位置。只有獨立尺寸會寫入。Inventor 重算公式後，工具核對座標、原生識別與雙向相依圖。最多檢查 64 個相連尺寸，少列任一讀取端、外部相依、循環或解算偏移都會中止。這項操作不會設定非均一權重。

## 透過共用長度調整塑膠件（CAD-15）

以 native_forms 的 specialized.kind 盤點節點，將 name、reference_hash 與 geometry_version 放入 specialized.inspect。若尺寸列帶有 driver，先檢查這個使用者參數的名稱、原式、數值及 reader_hashes。只支援可識別的獨立正長度及同一特徵內可反解的尺寸。

在 inspect.change 填入 expected_fingerprint 與 dimensions。每一列提供 name、reference_hash、expected_expression、units、value，以及來自 driver.reference_hash 的 driver_hash。例如 BossSpan 由 4 改為 5 時，兩個目標值分別是 10 與 0.625，沿用乘 2 和除 8 的原式。省略讀取端或反推出兩個不同的 BossSpan 都無法提交。先預演，再於 change 設定 commit=true。

## 重建跨越內外軸肩的橫孔（CAD-26）

以 reconstruct_plan 讀取階梯軸的 STEP 幾何。對垂直橫孔，分別核對 source_crossed_inner_shoulders 與 crossed_inner_shoulders 的內壁分段資訊、部分切入狀態以及外側軸肩，再透過 bores 指定孔徑。先用 validate_model 驗證回傳的 recipe，並在新零件用 build_model 比對材料體積。局部切入限於支援的中央內壁，切線退化、橫孔斜交或無法唯一配對的分段會被拒絕。

## 準備組合檔空間掃掠截面（CAD-28）

1. 以 assembly_cut_plan 檢查完整的 3D 三次曲線來源與導軌。確認 ordered_proxy_chains、proxy_binding、fingerprint 和參與的實例。僅支援完整綁定的原生路徑，不接受陣列或近似分段。
2. 在 assembly_cut_trial 傳入原來的 cut、fingerprint 以及 prepare_spatial_profile。後者要有唯一的 sketch_name、從計畫取得的 expected_proxy_binding 和 confirm_profile_only=true。確認預演回復後才用 assembly_cut 提交。
3. 核對 result 中的 profile_only=true、sweep_created=false、removed_mm3=0。此操作建立工作平面與原生截面草圖，實體保持原狀。若需在 Inventor 執行掃掠，依 selection_order 核對截面、主路徑、導軌、縮放與參與件。完成後用 assembly_sweep_audit 加上 expected_section_key，值取自 result.sketch_key。只建立截面時，稽核必須拒絕。

## 聯立求解掃掠兩端的長度（CAD-29）

對既有 IAM 掃掠，用 assembly_cut_edit_plan 指定 sweep_route 的目標路徑，接著用 assembly_cut_edit_trial 預演與 assembly_cut_edit 提交。支援一條平方和開根號公式及一條獨立的一次關係。例如入口為 sqrt(Rail * Rail + TrimRail * TrimRail)，出口為 Rail - TrimRail + 5 mm。將入口和出口從 5、6 改為 10、7 時，兩個原生參數應從 4、3 變成 8、6。要求唯一的正解和一致的原生相依關係。

## 檢查自由造型編輯器（CAD-40）

由 native_forms 取得既有 Freeform 的 name、reference_hash 及 geometry_version。先用 edit.enter=true 進入該節點，沿用回覆中的最新版本，再以 enter=true 和 inspect_active=true 查詢同一節點。回覆包含 active_command、public_selection_count、public_selection 及八個工具的 enabled 和 can_request。檢查時不可同時發出 interactive_command。

實測選取一個面或一個頂點時，公開集合都只提供一個序號。沒有座標就省略 point_mm，不能憑序號推定控制點身份。手動結束作用中命令並清空選取後，再以 enter=false 退出。此功能不會寫入私有控制籠或權重。

## 傾斜內側環面的曲率界限（CAD-41）

在 body_extrema 的 bounds 啟用 tight_trims 及 analytic_walls。對規則環面，若世界座標包圍盒太寬，工具可沿自身軸向檢查修剪邊界，並排除面內的駐值圓。檢查 min_abs_per_mm 的界限、收斂狀態、witness.method 和 trim_edge。ring_trim_extent 表示使用修剪邊界。缺少排除依據時，ring_fallbacks 可查原因，並保留較寬的界限或回報未收斂。

## 修補跨來源板片的分岔開口（CAD-42）

在 mesh_partition 同時設定 infer_regions=true、infer_mixed_rims=true。先不帶 fill_loops 預覽。檢查每一圈的所屬區域、平面誤差、候選配對與交疊排除結果。只接受可唯一判定的分岔端點連接。確認後以相同三角形、容差及選項，帶回 fingerprint 和完整的 fill_loops 編號。可再用 mesh_heal 核對每個獨立殼的缺邊與相交。支援的平面開口不涵蓋任意交叉或相觸的殼。

## 重現測試

以 Windows 上的 Python 3.11 以上版本與相同建置的執行檔重跑。將 SERVER 換成可執行檔路徑。離線測試不會開啟 Inventor，檢查範圍包含工具結構、規劃、拒絕條件或幾何計算，依各腳本而定。

~~~powershell
foreach ($case in 'formula88','driver88','steps88','shoulder88','section88','diagonal88','editor88','tilt88','mesh88') {
    python -B -X utf8 "tests/verify_$case.py" SERVER --offline
    if ($LASTEXITCODE) { throw $case }
}
~~~

另可在能載入 FreeCAD 和 Part 的 Python 環境執行 verify_steps88.py SERVER --occ，核對 STEP 體積、表面積、重心與移除材料的一次矩。實機測試還需要 pywin32、Inventor 2023、閒置的工作階段及各腳本指定的範本或原始測件。原生 CAD 檔、個人設定、機器路徑及實機紀錄均不隨精簡原始碼包散布。
