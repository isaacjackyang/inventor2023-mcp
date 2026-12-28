# dev.86 建模指南

本版沿用 398 個 MCP 工具。距離使用 mm，角度使用度。原生操作前應重新取得作用中文件的 `document_id`。儲存或切換文件後，請重新讀取識別碼及幾何版本。

## 修改零件與組合件

* `inventor_reshape_control` 同時指定 `native_basis=true` 及 `preserve_bindings=true`，可在單獨儲存且未修改的 IPT 上，保留支援的控制多邊形約束並移動自由內點。平面可核對共點直線、點重合、對齊與點距，空間可核對單一控制多邊形的點距與固定點。先在副本預演，檢查復原與重做紀錄再提交。不可同時指定 `preserve_grounded`，也不能改動受保護的點或權重。
* 在 IAM 的平面掃掠切除中，若相鄰相切圓弧各有獨立半徑和三點角度尺寸，可用 `inventor_assembly_cut_edit_plan` 設定 `change.kind="sweep_route"`。在 `path` 逐段指定從 1 起算的 `segment` 和新的 `radius_mm` 或 `angle_deg`。先用同一指紋預演 `inventor_assembly_cut_edit_trial`，確認原件復原、指紋仍有效，才呼叫 `inventor_assembly_cut_edit`。任意空間導軌不在此範圍。
* `inventor_reconstruct_plan` 可辨識單支垂直橫鑽跨越多個外軸肩。支援實心軸和內徑不變的軸套。在 `model.radial_drills` 內，`source_crossed_shoulders` 和 `crossed_shoulders` 按軸向排序，列出縮放前的 `station_mm` 和兩側外半徑 `outer_radii_mm`。單肩保留原欄位。斜鑽、僅相切、跨肩時部分接觸內孔及端部穿出不適用。

## 曲率與網格

* `inventor_body_extrema` 對可用軸向範圍限定的環面，使用修剪面外框求曲率下界，並在實際邊界核對單側上界。檢查 `converged`、`width` 與 `tolerance`。若證據為 `ring_axial_extent`，`trim_edge` 是該面的邊序號，從 1 起算，`one_sided` 表示由此面內部逼近。其他情況保留原有細分與拒絕規則。
* 封閉網格分岔修復可處理同一空腔中互觸的材料島。`material_plan.branch_islands` 列出從 1 起算的區域編號。材料島須有相同祖先，且與包覆面嚴格分離。空腔相觸、穿殼及來源不明的開口分岔仍拒絕。

## 原生塑膠與自由造型節點

下例的 `inv` 是測試用的 MCP 呼叫器，會補上 `inventor_` 前綴。先查詢清單。開啟指令需要可見、閒置的 IPT、空的選取集及非靜默模式。

```python
kind = "freeform"
def query(did, **fields):
    return inv("native_forms", dict(document_id=did, specialized=dict(kind=kind, **fields)))

before = query(did)
handoff = query(did, begin=dict(interactive=True,
                                expected_fingerprint=before["fingerprint"],
                                primitive="box"))
assert handoff["requested"] and not handoff["committed"] and not handoff["saved"]
```

`freeform` 可選 `box`、`cylinder`、`plane`、`face`、`quadball`、`sphere` 或 `torus`。若改為 `boss`、`grill`、`lip`、`rest` 或 `snap_fit`，請省略 `primitive`。在 Inventor 內完成或取消指令，再讀取當前文件識別碼。下例檢查只新增一個節點的情況。

```python
after = query(refreshed_did)
old = {v["reference_hash"] for v in before["features"]}
added = [v for v in after["features"] if v["reference_hash"] not in old]
if len(added) == 1:
    node = added[0]
    details = query(refreshed_did, inspect=dict(
        name=node["name"], reference_hash=node["reference_hash"],
        geometry_version=after["geometry_version"]))
```

回讀包含原生參數、目前保留的面、曲面分類與面積。面積以 mm² 回傳。取消、抑制、過期、編輯中或健康狀態異常的節點不得視為建立成功。此功能未提供 T-spline 控制籠或權重寫入。

### 核對凸柱偏移與自由造型編輯

在原生凸柱對話框完成方向與位置設定後，重開並用上面的查詢重新核對節點。在這次只有一個 8 mm 偏移參數的測件上，先比對 Inventor 顯示的偏移尺寸和該參數的名稱，再把偏移量調為 10 mm。每份文件的參數名可能不同。對其他文件，請先在副本確認尺寸用途和運算式，不宜只靠目前數值選取。

```python
assert details["kind"] == "boss"
param, = [p for p in details["parameters"] if p["name"] == verified_offset_name]
assert param["model_value_mm"] == 8 and param["expression"] == "8 mm"
change = dict(name=param["name"], expected=param["expression"],
              expression="10 mm", min_mm=7.99, max_mm=10.01)
reply = inv("batch_parameters", dict(document_id=refreshed_did, changes=[change]))
```

套用後先重新查詢幾何版本，核對原特徵鍵、參數鍵與實體變化後再儲存。原先的幾何版本不能用於修改後的檢查。

針對已完成的 Freeform 節點，將下例的 `details` 換成重新讀回的原生特徵。呼叫 `edit` 時不用提供 `specialized`。

```python
assert details["kind"] == "freeform"
ref = {k: details[k] for k in ("name", "reference_hash", "geometry_version")}
editor = inv("native_forms", dict(document_id=refreshed_did, edit=dict(ref, enter=True)))
assert editor["in_edit_mode"]
```

在原生編輯器內切換控制籠顯示，用 Flatten 選擇四個不共面的相鄰控制點，檢查自動擬合預覽並完成子命令。結束造型編輯時，可在 Inventor 按 Finish Freeform，也可以使用同一特徵的最新幾何版本和 `enter=false`。完成後重新查詢節點、面積及實體體積。這次實測能重新進入同一特徵，但無法直接從輸出面回推控制籠。

## 重現測試

在 Windows 以 `cargo build --locked` 編譯。將下方指令的 SERVER 換成執行檔路徑。使用 Python 3.11 以上，保留 assert 檢查。

```powershell
foreach ($case in 'point86','chain86','steps86','shoulder86','mesh86','forms86','bounds85') {
    python -B "tests/verify_$case.py" SERVER --offline
    if ($LASTEXITCODE) { throw $case }
}
python -B tests/verify_bounds85.py SERVER --offline --band
```

用附有 Part 模組的 FreeCAD Python 執行 `tests/verify_steps86.py SERVER --occ` 可獨立比對 STEP 幾何。原生測試需 pywin32、Inventor 2023 和全新測試資料夾，例如 `python -B tests/verify_forms86.py SERVER --live target/forms86/Run1`。此測試檢查六種節點清單與靜默模式的拒絕行為，不會自行開啟對話框。請使用空白工作階段。部分原生回歸需要原開發環境的固定雜湊範例，原始碼包未附 CAD 檔。
