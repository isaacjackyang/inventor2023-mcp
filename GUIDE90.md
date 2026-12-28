# dev.90 建模指南

先用 inventor_status 與 inventor_documents 檢查目前的文件。以下工具省略 inventor_ 前綴。每次儲存、切換或重開後請重取 document_id 與幾何版本。長度以 mm 表示。若要保留實機試算產物，請先指定獨立的 INVENTOR_MCP_OUTPUT 目錄。

## 跨特徵公式與樣條（CAD-06）

先以 inspect_control_spline 查詢。若 linked_dimensions 有值，請檢查完整的輸入與讀取端。從 linked_user_lengths 取得獨立的使用者參數，然後在 reshape_control 啟用 native_basis、preserve_bindings、solve_bindings 及 preserve_formulas。把獨立參數的目標與全部 reader_keys 填入 user_lengths，把外部公式的 name、parameter_key、expected_expression 和目標 value_mm 填入 linked_dimensions。edits 仍須列出受影響控制點的位置。

例如原參數從 5 改為 6，若兩個外部公式分別為三倍和四倍，目標必須為 18 及 24。先以 commit=false 比對 formula_edges、linked_dimension_changes 和控制點識別，再提交。只改獨立的字面長度，所有公式交由 Inventor 求解。讀取端不全、身分或原式改變及目標不合都會失敗。此選項限同一零件中的 mm 參數，無法用來直接寫入原生控制點權重。

固定樣條使用 edit_nurbs。省略 input.rational_tolerance_mm 會要求 Inventor 保留精確原生基底、權重和端點，回讀不符即中止。若允許有界近似，可在每次編輯明確指定容差，例如 0.001 mm。此時原始權重與有理定義保存在原樣條的 AttributeSets。實際草圖使用多項式三次曲線，原生權重仍為等權。重開後以 inspect_nurbs 比對 source、native_source、native_rational 及 rational_bound_mm。改回等權時移除額外定義。

## 塑膠件（CAD-15）

* 在含有原生塑膠特徵的已存檔零件上查詢 native_forms.specialized。使用 new_from_template 時先傳 expected_fingerprint 和 copy_entire_part=true。核對預覽清單，另在 Inventor 確認整份來源 IPT 的幾何與屬性都能複製，再連同 template_sha256 與 commit=true 提交。這會開一個以整份範本建立的未存檔 IPT。只使用可複製的範本，副本可能包含原件的材料、自訂屬性和專案資料。實機已驗證 Boss，另四種塑膠特徵已檢查介面。
* 從 driver.via 核對中間層的公式，driver_hash 填根參數的 reference_hash。一併指定該根參數的所有末端尺寸。
* 限單一實體。用 plastic_plan 的 mount 或 plastic 的 input.mount 指定 document_id、geometry_version、origin_mm、x_direction 和 y_direction。切窗須給定 cut_depth_mm。nurbs_rest 及 nurbs_grill 可使用樣條輪廓。建立結果為一般可編輯的草圖與實體特徵。投影方向固定在所選局部座標系。
* 由四段正規有理二次曲線組成的完整圓和橢圓會轉成原生圓或橢圓。其他有理輪廓預設要精確回讀。在 mount 明確指定 rational_tolerance_mm（0.00001 至 0.01 mm）才允許改用誤差有界的三次多項式。預覽時檢查 nominal_panel_metrics.native_profiles 每圈的 kind、spans 和 approximation_bound_mm。這是曲線誤差上界，切除與接合的體積須另外核對。
* 在 snap_fit_path 的 auto_route 指定 lift_limits_mm，另以 snap_fit_check.contact_history 的 pads 和 steps 試算固定接觸站的小撓度梁。接觸分析需另給載入歷程。

## STEP 加工辨識（CAD-26）

在 reconstruct_plan 傳入 source.path、body=1、mode="machined"、axis、x_direction 和 center_mm。軸線與橫向方向定義加工座標。檢查 model.bores、model.flats 和 model.comparison 的進料與移除體積、雙向差集和剩弧。改尺寸時用 bores 或 machined_flats 指定對應原值與新值。先驗證 recipe，再在新 IPT 建立。幾何不唯一、布林結果無效和差集超限時請核對原件。此模式需要本機 FreeCAD 1.1 及 PythonOCC。

## 組合件（CAD-28、29）

先用 assembly_cut_curves 取得具名草圖元素的 reference_hash。用 assembly_sweep_audit 核對建立後的特徵、截面及來源鍵。assembly_cut 的 spatial_sweep 可用 iam_sources.path 和 iam_sources.guide 各指向具名 IAM 草圖中的原生元素。先用 assembly_cut_trial 確認參與實例、來源身分與切除量。再建立單一組合件掃掠，修改來源時檢查切除量與特徵鍵。Inventor 拒絕的幾何不會自動改用分段切除。實測通過的組合是在兩個平面各有一條具名 IAM 草圖直線，配合多邊形或圓形截面。跨平面相切雙弧的原生建立遭拒。IPT 的 3D 投影在測件上失去關聯，不能視為會跟隨來源。

更新既有掃掠前檢查每一段的識別與驅動參數，主路徑與導軌分別核對。多輸入非線性方程須給定一致且可識別的目標。擬合樣條控制的是擬合點，請以重建後曲線確認長度。跨檔孔位同步的 additional_sources 與 transfers 會讀取各來源值，不會寫回支援零件。

assembly_cut_edit_plan 支援既有旋轉特徵的 revolve_limit。核對 extent 的 from、to、方向與近遠解。終止面可來自工作平面或具名實例的實體面。原有角度定義則核對 angle_guard 及參數識別。面終止支援計畫與前置檢查，實機測件的 IAM 工作平面狀態及終止方向未能完整讀回，這種情況會拒絕提交。這項修改保持原終止類型。既有雙向角度可以各自調整。它不會把既有單向特徵換成另一個雙向特徵。

## 原生自由形體（CAD-40）

1. 對已儲存且無未存修改的獨立 IPT 呼叫 native_forms。從 freeforms 取得 name 與 reference_hash，再加上 geometry_version 傳入 cage。核對 before.controls 的座標及正權重。
2. 在 cage.change 提供原檔 source_sha256 和 edits。控制點從 1 起算，例如 {"index":26,"point_mm":[30,0,0],"weight":1.1}。請先執行預覽。
3. 用預覽指紋確認 confirm_copy，核對新檔雜湊、體積、原生特徵鍵及 editable_after_reopen。輸出在獨立目錄。原檔保持原狀。

此功能使用 Inventor 2023 IPT 的 TS0200 記錄，限符合檢查的單一自由形體與單實體。寫入只作用在暫存副本。所有相符記錄必須一致且維持長度。若原生重算、另存或重開回讀有差異，即中止輸出。請保留原始設計檔。

## 同面厚度及曲率（CAD-41）

在 body_extrema.bounds 指定 include_same_face=true 和 wall_pairs=[[i,i]]，圓柱等解析面另啟用 analytic_walls。tight_trims 會嘗試將有理樣條邊分成保守包圍盒。minimum_opposed_distance_mm 是法向相對的弦長，minimum_material_wall_mm 另核對實體內部中點與兩側最近命中。這兩者會受 opposed_deg 影響。檢查 converged、unsupported_faces、unsupported_pairs 與 stop。若支撐面和原生求值不同，保留已驗證的單側界限，缺少的界限為 null。未收斂時不可把見證點的單次量測當成全域極值。

## 複雜交線及補面（CAD-42）

mesh_heal.solidify 需 FreeCAD 1.1 及 PythonOCC。先執行預覽並核對每個區域的體積、材料和空腔，確認後才傳 confirm_copy=fingerprint。輸出為獨立 STEP。原檔和 Inventor 既有特徵不會被改動。

* input.kind="triangles" 可使用 4 到 1024 個有方向的三角形。rule="positive" 只保留正繞數區域，nonzero 保留所有非零區域，odd 採奇偶規則。相接開口可以 closing_loops_mm 明確指定有方向的平面邊圈，省略重複終點。每個半邊必須抵消原有的未配對邊，並設定總補面面積上限 max_cap_area_mm2。
* input.kind="file" 和 rule="sew" 直接縫合單一 STEP 殼體的曲面。max_cap_area_mm2 預設為 0。設定正值可補平面閉圈，總面積不能超出預算。原有樣條面保留曲面表示。非流形接縫、無法閉合的邊或讀回幾何不符都不會輸出。

## 重現測試

在 Windows 使用 Python 3.11 以上版本。將 SERVER 換成同一版執行檔。離線測試使用各腳本內的合成資料。

~~~powershell
Get-ChildItem tests/verify_*90.py | ForEach-Object {
    python -B -X utf8 $_.FullName SERVER --offline
    if ($LASTEXITCODE) { throw $_.Name }
}
~~~

能載入 FreeCAD、Part 及 PythonOCC 的 Python 可另跑 verify_machined90.py 和 verify_regions90.py 的 --occ。原生測試需 pywin32、Inventor 2023、英文公制範本及閒置工作階段。每次使用空的新目錄，等文件和靜默設定復原後才執行下一項。若只開著一個未修改的空白零件，可加 --allow-blank。

~~~powershell
foreach ($case in 'linked90','rational90','guided90','fit90','fold90','mount90','mount_curves90') {
    python -B -u -X utf8 "tests/verify_$case.py" SERVER --live "target/$case/Run1"
    if ($LASTEXITCODE) { throw $case }
    python -B -X utf8 "tests/verify_$case.py" SERVER --saved "target/$case/Run1"
    if ($LASTEXITCODE) { throw $case }
}
~~~

原始碼包不含原生 CAD 檔、實機紀錄或個人設定。cage90、driver90、mold90、norm90 等實測需要另備雜湊相符的原生樣本。
