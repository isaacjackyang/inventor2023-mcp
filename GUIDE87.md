# dev.87 建模指南

本版沿用 398 個工具。以下用工具名稱及輸入欄位說明新增能力。原生編修應先從 inventor_status 和 inventor_documents 取得目前文件，每次啟用、另存或重開後重新取得 document_id。所有長度以 mm、角度以度表示。

原生特徵、控制樣條編修、組合切削的編修試算與套用沿用長作業預設時限 600 秒。若已設定 INVENTOR_MCP_TIMEOUT_SECONDS 則採用原設定。用戶端也需允許足夠的等候時間。逾時後請先檢查原件、暫存副本與 Inventor 目前狀態，確認工作完成後再送下一次請求。

## 有尺寸的樣條控制點（CAD-06）

使用 inventor_inspect_control_spline 檢查原生控制點和約束。對已儲存的獨立 IPT，於 inventor_reshape_control 的 set_pole 操作同時指定 native_basis、preserve_bindings 與 solve_bindings 為 true。可一併移動自由點和具有支援距離尺寸的內部控制點。從所有目標位置計算點距，直接驅動的尺寸只接受獨立 mm 常數，參考尺寸交由 Inventor 重算。固定點、退化點距、相衝的直線或對齊關係均不能強行覆寫。

先預演，再使用相同來源和目標確認變更。檢查輸出的點位、尺寸、相依圖及原生鍵。操作保留原樣條的基底，不提供非均一權重寫入。

## 塑膠特徵尺寸與 Freeform（CAD-15、CAD-40）

以 inventor_native_forms 的 specialized.kind 選 boss、grill、lip、rest、snap_fit 或 freeform，取得清單和 geometry_version。把名稱、reference_hash、geometry_version 放入 specialized.inspect。僅使用這次讀到的特徵參數和 fingerprint。

塑膠特徵可在 inspect 加入下列 change。範例中的識別值必須換成現行查詢結果。

~~~json
{
  "expected_fingerprint": "本次檢查的 fingerprint",
  "dimensions": [
    {
      "name": "d5",
      "reference_hash": "d5 的 reference_hash",
      "expected_expression": "8 mm",
      "units": "mm",
      "value": 10
    }
  ],
  "commit": false
}
~~~

一次可選 1 至 16 個獨立的 mm 或 deg 常數。只接受健康、單一實體、已儲存、沒有檔案相依、單一模型狀態的 IPT。先在隔離副本試算，再檢查原件與復原歷程。以同一組資料設定 commit=true 時仍會重做試算。結果須通過實體有效性、體積變化、面類別數量、參數原生鍵及非指定參數檢查。工具不會自動存檔。需要重新建立特徵、更換支承或修改關聯公式時，仍需使用 Inventor 的編輯器。

Freeform 在完成編輯的狀態下可用 inspect.probes_mm=[] 取得 output_check.samples_mm，每張剩餘面取一點。保留座標，完成改形後重新取得特徵與幾何版本，將舊座標放入 probes_mm。回傳每個舊點在全部現有修剪面上最近的點、距離和當前面序。最多 512 點及 8192 組點面配對。最大值只代表指定樣本，不能推論全域誤差。

原生編輯請先用 edit.enter=true 開啟指定 Freeform，清空選取並結束其他命令。再次指定 enter=true 與 interactive_command 可請求 edit_form、flatten、align_form、insert_point 或 subdivide，前提是 Inventor 顯示中、非靜默且指令可用。手動操作完成後用最新幾何版本及 enter=false 結束。requested 只表示已送出指令。輸出面、獨立曲面及原生 T-spline 控制籠須分別解讀，本版未提供原生籠點或權重寫入。

## 跨肩鑽孔（CAD-26）

inventor_reconstruct_plan 選用 turned。直角橫鑽跨越多個外徑台階時，支援局部切入同一段固定內徑。分別查閱重建前後的 partial_lumen 與 crossed_shoulders 紀錄，並以預期舊直徑和新直徑提出改孔。相切、孔位不確定或不符合目前幾何條件的個案會被拒絕。斜穿多肩、內徑變化與任意多孔交線仍須另行處理。

## 組合件的掃掠與尺寸（CAD-28、CAD-29）

在 IAM 預覽固定直線主路徑和獨立 IPT 的 3D 三次樣條導軌時，保留原始 cut 與 proxy_refresh_key。修改導軌控制點後用原始 cut 及 refresh_proxy_key 重算。核對 ordered_proxy_chains、路徑長、導軌長、末端比例和切削體積。固定直線的起點、框架和長度仍須匹配。此操作只更新預覽，尚未在 IAM 寫入單一精確空間掃掠。

既有可編修掃掠的局部長度公式可使用正係數二次式，例如 Rail * Rail / 8 mm + 3 mm。當 Rail 同時出現在 Rail + TrimRail - 4 mm，需一起指定兩個目標長度。由 5、6 mm 改成 11、8 mm 時，Rail 應由 4 變為 8 mm，TrimRail 由 6 變為 4 mm。先反求唯一正根再代入聯立式，並以原式驗算。若相依尺寸未全部指定、驅動量無法唯一確定、不是正值或有外部相依，請先檢查相依圖。一般非線性與跨檔公式尚未支援。

## 內側環面與分岔補洞（CAD-41、CAD-42）

對規則圓環選 inventor_body_extrema 的 bounds.analytic_walls 和 tight_trims。若完整軸向包圍範圍能排除兩條拋物圓，單一邊界迴圈可利用原生面上的點辨識內側。取圓環主半徑 R、管半徑 r 及子午角餘弦絕對值下界 c，內側兩主曲率絕對值的下界取 c/(R−rc) 和 1/r 的較小值。仍須比對原生邊界見證點，條件不足時回到細分搜尋。不得將未收斂區間視為精確解。

inventor_mesh_partition 的 infer_regions=true 可處理有孤立平面開口的分岔。每個環都要位於同一張原始分岔面，不能碰到分岔邊或其他開口。平面誤差上限為 planarity_mm 和 1e−8 mm 兩者較小者。所有候選配對使用同一組封口，只有唯一無內部重疊的有效配對才能繼續。獨立空腔和島殼仍須封閉，需指定 nested_voids=true。先審閱預覽的每一個補洞環，再提供完整 fill_loops 和原始指紋。開口來源混雜、複雜自交、穿殼與相觸不會透過猜測分配。

## 重現測試

在原始碼根目錄、開啟 Python 斷言，將 SERVER 換成執行檔路徑。離線檢查不會編輯 Inventor 文件。

~~~powershell
foreach ($case in 'solve87','native87','shoulder87','steps87','line_rail87','parabola87','coupled87','bounds87','mesh87') {
    python -B -X utf8 "tests/verify_$case.py" SERVER --offline
    if ($LASTEXITCODE) {throw $case}
}
~~~

有 FreeCAD 和 OCCT 的 Python 環境可另執行 tests/verify_steps87.py SERVER --occ。原生實機驗收需要 Inventor 2023、指定的公制範本及各測試的本機輸入件。可攜包不附原生模型、實機紀錄或使用者工作目錄。
