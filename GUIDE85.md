# dev.85 建模指南

本版維持 398 個工具。下列片段中的 `inv` 表示已連線的 MCP 呼叫器，測試程式用 `request(rpc)` 建立。每次儲存、重開、換檔後，重新取得作用中文件的 `document_id`。所有長度與半徑均以 mm 表示。修改規則半徑或新增曲面前，先儲存獨立且只有一個模型狀態的 IPT。預演會在同資料夾建立暫存副本，撤銷副本的開啟交易並比對復原與重做紀錄。

## 原生規則圓角

用 `inventor_native_forms` 讀取目前零件的 `rule_fillets` 和 `geometry_version`。下例在可見且閒置的 IPT 開啟 Inventor 的 Rule Fillet 指令，需先清除目前選取。

```python
state = inv("native_forms", {"document_id": did})
reply = inv("native_forms", {
    "document_id": did,
    "begin_rule_fillet": {
        "geometry_version": state["geometry_version"],
        "expected_rule_count": len(state["rule_fillets"]),
        "interactive": True,
    }
})
```

`requested` 只代表指令送出。請在 Inventor 選來源、規則、半徑和排除邊，完成或取消後再呼叫其他工具。測試零件為 64 × 40 × 10 mm 方塊，在 Z = 10 mm 的面選用 Face、All Edges 及 1 mm 半徑，利用 Exclude Edges 排除 Y = 0 的長邊。上游缺口抑制時，另外三邊會倒圓。

重新讀取文件代號與清單，找出新增節點。以下示範修改只有一個獨立公制半徑且全部輸出面半徑相符的原生規則圓角。請以實際節點名稱與參數核對，勿假設各文件都有相同名稱。

```python
state = inv("native_forms", {"document_id": did})
node = next(n for n in state["rule_fillets"] if n["name"] == "Rule Fillet1")
query = dict(kind="rule_fillet", name=node["name"],
             reference_hash=node["reference_hash"],
             geometry_version=state["geometry_version"])
def inspect_rule(q):
    return inv("native_forms", dict(document_id=did, rule_inspection=q))

audit = inspect_rule(query)
param, = audit["parameters"]
resize = dict(parameter=param["name"], parameter_hash=param["reference_hash"],
              expected_radius_mm=1, radius_mm=1.5)
request_args = dict(query, expected_fingerprint=audit["fingerprint"], resize=resize)
trial = inspect_rule(request_args)
```

核對 `trial["history_verified"]`、`trial["source_unchanged"]`、`trial["result"]["after"]`、輸出面的半徑和面數。要正式套用時，以同一份要求把 `resize.commit` 設成 `true`。原生規則負責之後的重新選邊。這項修改不會改寫原生選邊條件。多個參數、含公式、已有驅動或相依關係的尺寸，或原生面半徑無法核對時會停止。一般 FilletFeature 不支援這項修改。

## 重讀組合件內已變更的 3D 曲線

對完整綁定的三次曲線呼叫 `inventor_assembly_cut_plan`，保存回傳的 `cut`、`proxy_binding` 和 `proxy_refresh_key`。僅需要偵測變動時，沿用 `expected_proxy_binding`。若已知來源控制點有修改，要重新取得曲線，則在 IAM 更新後使用下列方式。

```python
new = inv("assembly_cut_plan", dict(
    source={"document_id": current_iam},
    cut=original["cut"],
    refresh_proxy_key=original["proxy_refresh_key"],
))
```

核對 `proxy_refresh.changed_spans`、`ordered_proxy_chains` 及 `travel.seed_volume_mm3`。同一請求只能使用其中一種核對方式。來源零件、實例、草圖、曲線身分或順序不符時須重新規劃。這是唯讀重算，仍無法建立單一原生 IAM 空間掃掠。

## 從既有支撐面建立有理 B 樣條曲面

以 `inventor_native_forms.output_face` 讀取 `body`、`face` 和 `geometry_version` 指定的 B 樣條面。先核對方向、階數和尺寸。讀取結果為 `face_info` 時，可依下例準備隔離試算。

```python
spec = {key: face_info[key] for key in
        ("body", "face", "geometry_version", "creator_hash")}
spec["preview"] = dict(
    carrier_sha256=face_info["carrier_sha256"],
    edits=[dict(index_uv=[1, 1], weight=1.5)],
    samples_uv=[[0.4, 0.6]],
)
spec["sheet"] = {"name": "RationalCopy"}
result = inv("native_forms", {"document_id": did, "output_face": spec})
```

控制點索引從零開始，`point_mm` 可指定新的絕對位置。僅支援開放、夾持且邊界可建立有效曲面的支撐面。檢查 `result["sheet"]["result"]["readback"]` 後，將 `sheet.commit` 設成 `true` 並填入試算回傳的 `sheet.fingerprint`，以相同輸入重送。用正式回傳的 `sheet.result.work_surface`、`body: 1`、`face: 1` 及新幾何版本讀回。新增的是獨立且未修剪的曲面。原特徵與修剪邊界保留，不能藉此修改既有 Freeform 的 T-spline 控制籠。

## 環狀彎管的厚度與主曲率

在 `inventor_body_extrema` 指定來源、實體及下列 `bounds`。先用 `inventor_geometry` 查明同一個實體的兩個環面索引，以下以 1 和 2 示意。

```json
{"curvature_faces":[1,2],"wall_pairs":[[1,2]],"analytic_walls":true,"tight_trims":true,"max_cells":512,"distance_error_mm":0.0001,"curvature_error_per_mm":0.00001}
```

僅適用主半徑大於管半徑的規則圓環面。檢查 `unsupported_faces`、`unsupported_pairs` 與各項 `converged`。幾何對向距離與材料厚度分別見 `minimum_opposed_distance_mm` 及 `minimum_material_wall_mm`。後者還需確認中點在材料內及兩側首次命中。只需曲率時傳 `wall_pairs: []`。結論限於指定的面和面對，沒有涵蓋同一面折返。

## 驗證

在 Windows 的原始碼目錄執行。實機模式需安裝 Inventor 2023、英文公制範本及 pywin32。先讓 Inventor 保持開啟且沒有其他文件。實機測件、驗收資料與設定請保留在本機。規則圓角實機測試還需要特定的原生測件，精簡包只提供該測試的離線模式所需資料。

```powershell
cargo build --release --locked
$exe = 'target/release/inventor2023-mcp.exe'
foreach ($case in 'rule85','rail85','carrier85','bounds85') {
    python -B -X utf8 "tests/verify_$case.py" $exe --offline
    if ($LASTEXITCODE) { throw $case }
}
python -B -X utf8 tests/verify_bounds85.py $exe --live target/bounds85/Run1
python -B -X utf8 tests/verify_bounds85.py $exe --saved target/bounds85/Run1
```

要單獨檢查截面被修剪的彎管，可在 `verify_bounds85.py` 加上 `--band`。這個測件只保留外側 120°，母曲面上的零曲率位置已被裁掉。測試會核對真值 1/66 mm⁻¹ 是否在上下界內。若 `converged` 為 `false`，請保留區間，不能把任一端點當作確定的極值。

組合件導軌測試的 `--both` 會同時修改來源 IPT 的主路徑和導軌，兩個控制點各移動 0.25 mm。儲存結果的核對模式會自動判讀修改了哪些曲線。下列實機命令必須逐一執行，每次使用新的測試目錄。

```powershell
python -B -X utf8 tests/verify_bounds85.py $exe --offline --band
python -B -X utf8 tests/verify_bounds85.py $exe --band --live target/bounds85/Band1
python -B -X utf8 tests/verify_bounds85.py $exe --band --saved target/bounds85/Band1
python -B -X utf8 tests/verify_rail85.py $exe --both --live target/rail85/Both1
python -B -X utf8 tests/verify_rail85.py $exe --saved target/rail85/Both1
```
