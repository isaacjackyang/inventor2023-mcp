# dev.83 建模與驗證

沿用 398 個 MCP 工具。所有新增寫入選項預設關閉。先讀取目前的文件識別碼、幾何版本及所需指紋。預覽後若有改動，請重新讀取。請在副本上確認結果，原生編輯成功後仍需另行儲存。

## 原生樣條及曲面

* **CAD-06**　先用 `inventor_inspect_control_spline` 取得原曲線的 `fingerprint`、節點與可用參數範圍。對開放三次、等權且內部控制點可自由移動的 2D 或 3D 控制點樣條，可在 `inventor_reshape_control` 設 `native_basis: true`，配合 `remove_knot` 或 `set_knot`。先做隔離試算，確認 `retained_knots` 為空、形狀誤差符合公差，再明確傳入 `commit: true`。曲線與端點保留，內部控制點的鍵可能重建。重讀後以新的參數域換算節點位置。此模式拒絕不等權寫入。
* **CAD-14**　`inventor_native_forms` 的 `rule_inspection` 接受 `kind`（`rule_fillet` 或 `fillet`）、`name` 和 `geometry_version`，可再指定 `reference_hash`、`expected_fingerprint`。核對參數、殘留面、半徑、面積與範圍。此操作唯讀，無法建立專用規則節點或在 MCP 結束後執行自訂規則。
* **CAD-40**　先在 `inventor_native_forms.output_face` 讀未修剪的 B 樣條支撐面，再加上以下 `preview`。索引從零開始，參數對正規化到 0 到 1。回傳控制點、權重、取樣前後的座標及位移。只支援開放、兩端夾持的支撐面。取樣最大值不保證是全域上界。原生 T-spline 編輯仍須交由 Inventor 的 Freeform 編輯器。

```python
preview = {
    "carrier_sha256": original["carrier_sha256"],
    "edits": [{"index_uv": [0, 1], "point_mm": [2, 4, 3], "weight": 2.5}],
    "samples_uv": [[0, 1], [0.2, 0.8], [0.5, 0.5]],
}
```

## 塑膠件、重建與組合加工

* **CAD-15**　`cylindrical_grill` 以徑向開孔製作四分之一圓筒格柵。`circular_rest` 可分別設定底座和肩部的直徑、高度與拔模角。參考 `tests/verify_plastic83.py` 的 REST 與 GRILL。卡扣單角接觸可設定 `contact.sliding`，提供 `coefficient`（0 到 1）及相對滑動方向 `keeper_direction`（`positive_x` 或 `negative_x`）。`auto_route.check_barrier` 可找出指定撓度內全被阻擋的行程截面。無路徑且沒有阻擋證明時仍無法斷定不可通過。未涵蓋多點接觸和靜摩擦。
* **CAD-26**　STEP 重建新增同站兩孔交叉、偏心孔局部穿入內腔和部分傾斜鑽孔。見 `tests/verify_drill83.py` 的解析幾何與獨立 STEP 比對。三孔同站、交界穿越外壁或台階等情形仍有限制。
* **CAD-28**　對使用 `source.document_id` 的組合件空間掃掠呼叫 `inventor_assembly_cut_plan`。檢查 `ordered_proxy_chains` 中的來源和擁有者。若取得 `proxy_binding`，可用 `expected_proxy_binding` 再驗一次。修改軌道、來源、順序或加工設定後須重新規劃。此檢查無法讓 Inventor 建立不支援的 IAM 掃掠，仍須查看計畫的可用狀態。
* **CAD-29**　同一路徑上的尺寸可反推單一長度參數，例如 `sqrt(Rail*Rail + 3 mm * 3 mm)` 從 5 mm 調到 √73 mm，Rail 從 4 mm 調到 8 mm。只接受能驗證唯一正根的指定形式。保留原生公式，先核對受影響的所有路徑尺寸，再隔離試算和套用。跨特徵、跨檔案或任意非線性公式不在此範圍。

## 厚度與網格

* **CAD-41**　`inventor_body_extrema` 在 `bounds` 設 `analytic_walls: true` 可處理合格的圓柱、球面，`tight_trims: true` 會利用直線和圓弧修剪邊縮小搜尋區。逐項檢查 `unsupported_pairs`、`converged`、`lower`、`upper` 及原生見證點。退化面、任意修剪及原生求值不符時不能保證全域收斂。
* **CAD-42**　`inventor_mesh_partition` 設 `infer_regions: true` 可在沒有來源標記時搜尋分岔的封閉實體。只接受完整搜尋後唯一、互不穿透的分區。開口、巢狀空腔、相交、多解或超過搜尋上限時不會自動指定歸屬。

## 重現測試

在 Windows 儲存庫根目錄執行。離線驗證檢查數學、請求或工具規格。原生驗證須另有 Inventor 2023 和 pywin32，關閉其他文件後用新的測試資料夾執行。檔案相依的舊版驗證模型不隨原始碼發送。

```powershell
cargo build --release --locked
$server = 'target/release/inventor2023-mcp.exe'
foreach ($case in Get-ChildItem tests/verify_*83.py) {
    python -B -X utf8 $case.FullName $server --offline
    if ($LASTEXITCODE) { throw $case.Name }
}
python -B -X utf8 tests/verify_control83.py $server --live target/control83/Run1
python -B -X utf8 tests/verify_control83.py $server --saved target/control83/Run1
```
