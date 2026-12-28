# dev.84 建模指南

本版沿用原有 398 個工具。長度使用 mm。先在副本預演，核對身分與相依關係後才決定是否套用。文件另存或切換後，須重新取得作用中文件的識別碼與幾何版本。

## 保留樣條上的接地控制點

先讀取 `inventor_inspect_control_spline`。原生開放三次等權控制點樣條可在 `inventor_reshape_control` 同時設定 `native_basis` 和 `preserve_grounded`。只有接地且未共用的內部控制點可接受這項保護。端點仍須維持原位。下面範例適用於內部節點相對位置為 0.5、0.75，且第二個控制點已接地的測件。

```python
curve = state["source"]["spatial" if spatial else "planar"]
a, b = curve["knots"][0], curve["knots"][-1]
args = {
    "document_id": state["document_id"],
    "sketch": state["sketch"],
    "spatial": spatial,
    "index": state["index"],
    "fingerprint": state["fingerprint"],
    "geometry_version": state["geometry_version"],
    "edits": [{"kind": "set_knot", "index": 6, "value": a + 0.625 * (b - a)}],
    "native_basis": True,
    "preserve_grounded": True,
    "tolerance_mm": 0.00001,
}
```

節點索引從 1 起算，包含兩端重複值。若要在同一原始測件測試移除節點，可把 `edits` 換成 `[{"kind":"remove_knot","index":6}]`。這兩個示範各自從原件開始。

原生刪點會重設節點。工具會推算能保留接地點的等距中間節點及刪點順序，重建目標基底，逐次核對點位、原生鍵與拘束。檢查 `grounded_control_count`、`deleted_control_indices` 和 `verified_basis_bound_mm`。若無法保留接地點、修改要求移動它，或保護點有其他附著，工具會拒絕套用。自由內點的原生鍵可能改變。不支援直接寫入非均一權重。要提交變更時請明確指定 `commit: true`。

## 正交鑽孔跨越一個外徑台階

使用 `inventor_reconstruct_plan`，將 `mode` 設成 `turned`，提供 `axis` 及 `x_direction`。在 `model.radial_drills` 比較 `source_crossed_shoulder` 與 `crossed_shoulder`。前者描述原件，後者描述改徑後的孔。若跨越肩面，可讀取 `station_mm` 與 `outer_radii_mm`。先核對孔名及目前直徑，再加入改徑要求。

```json
{"bores":[{"feature":"CrossBore001","expected_diameter_mm":6,"diameter_mm":5}]}
```

測件的台階位於軸向 30 mm，兩側外半徑為 16 與 12 mm。孔中心在軸向 28 mm，偏心 1.25 mm。直徑 6 和 5 mm 均跨過台階，4 mm 則恰好相切，應拒絕重建。這項功能限單一外徑台階及受支援的橫向正交孔。原始檔不會被改寫。

## 組合件掃掠的連續直角彎

`inventor_assembly_cut_edit_plan` 的 `sweep_route` 可修改前後接直線、中間兩段圓弧相切的受拘束平面路徑。共用接點須與相鄰圓心對齊，或兩圓心須有對應的水平或垂直對齊拘束。檢查既有特徵的路徑段號，再傳入 `change`。

```json
{"kind":"sweep_route","path":[{"segment":2,"radius_mm":3},{"segment":3,"radius_mm":4}]}
```

確認 `route_guard`、參與實例與預測切除量。用 `inventor_assembly_cut_edit_trial` 在隔離副本驗證，重新取得計畫指紋後才呼叫 `inventor_assembly_cut_edit`。同心、順序翻轉、缺少必要對齊或切線的情況會遭拒絕。任意轉角或跨草圖的空間掃掠仍有其他限制。

## 分岔外殼中的空腔和內島

`inventor_mesh_partition` 允許同時傳入 `infer_regions: true` 及 `nested_voids: true`。先從分岔部分推定唯一且內部互不重疊的外殼，再用嚴格分離的獨立閉殼判定空腔與內島。檢查 `branch_resolution.branch_exteriors`、來源面編號、`material_plan` 和淨體積。確認時沿用相同輸入及 `fingerprint`，並傳入 `fill_loops: []`。單有分岔且無獨立內腔時只使用 `infer_regions`。不要同時傳入手動分區 `region_faces`。

## 允許卡扣先退出再返回

`inventor_snap_fit_path` 預設只沿起訖位置之間的單一方向移動。若機構允許退出再進入，在 `auto_route.offset_limits_mm` 明確給出可用的最小及最大位移，兩者需在 0 至 100000 mm 內、嚴格遞增且包含兩端位置。以下卡扣的起點和終點都在位移 0 mm，直接撓曲會穿過扣座下橫條。

```json
{
  "design":{"name":"Latch","shape":{"kind":"snap_fit","side":"hook","arm_mm":3,"width_mm":8,"length_mm":26,"tooth_mm":2.5,"land_mm":2,"ramp_mm":7,"engagement_mm":1.5,"gap_mm":0.6,"keeper_mm":4}},
  "positions":[{"offset_mm":0,"deflection_mm":0},{"offset_mm":0,"deflection_mm":14}],
  "auto_route":{"max_deflection_mm":14,"offset_limits_mm":[0,15],"offset_steps":60,"deflection_steps":700,"check_barrier":true}
}
```

先檢查 `routing.direct_check`，再檢查 `routing.method` 是否為 `reversible_grid`。每次平移都檢查整段掃過的範圍，撓曲則扣掉兩個相鄰姿態間的運動誤差。搜尋時保留精確起訖位置。將 `routing.waypoints` 當作新的 `positions`，移除 `auto_route` 即可重播。以重播後的 `lower_bound_mm` 評估所選路徑的間隙。網格找不到路徑時，只有起訖位移之間不得不通過的截面才可用來證明全程受阻。

這是剛性扣座搭配指定位移懸臂的幾何估算。範例的 14 mm 撓度用於驗證尋路，未評估材料應力、失效、自接觸或實際施力。

## 重跑驗證

在 Windows 的儲存庫根目錄執行。離線模式涵蓋輸入及計算檢查。實機模式須使用 Inventor 2023、pywin32 及尚未使用的測試目錄。請關閉其他文件，並將測試檔留在本機。組合件實機測試依賴未隨原始碼發送的原始驗證檔。跨台階 STEP 的 `--occ` 檢查使用有 FreeCAD、Part 和 PythonOCC 的 Python 環境。

```powershell
cargo build --release --locked
$server = 'target/release/inventor2023-mcp.exe'
foreach ($case in Get-ChildItem tests/verify_*84.py) {
    python -B -X utf8 $case.FullName $server --offline
    if ($LASTEXITCODE) { throw $case.Name }
}
python -B -X utf8 tests/verify_ground84.py $server --live target/ground84/Run1
python -B -X utf8 tests/verify_ground84.py $server --saved target/ground84/Run1
```
