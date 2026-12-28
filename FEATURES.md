# 參照、特徵複製與畫面追蹤

下列名稱和索引只示範請求格式。操作前請用實際查詢結果取代文件識別碼、版本、鍵、尺寸和座標。

### CAD-02　修復組合件的跨檔投影

`inventor_repair_projection` 處理已關閉的 IAM 及其直接引用的獨立 IPT。先確認檔案來源可信，把所有必要的 IPT 路徑放進 `candidates`。先預覽即可取得對照表，來源仍在原處時也可以先記錄 `expected_edges`，之後搬移檔案或修改尺寸時用來核對原始邊。

```json
{"assembly":"C:/demo/Rig.iam","candidates":["C:/demo/new/Relocated.ipt","C:/demo/other/Plate.ipt"]}
```

- 依原生檔案內部識別碼配對，檔名相同不足以判定。兩份同源副本都有相同識別碼時會拒絕，請明確指定唯一要使用的版本。檢查 `sources`、`projections` 的草圖名稱、實例、相鄰特徵和長度。長度單位為 mm，無法取得時為 null。
- 若有舊記錄，將完整的 `expected_edges` 一起送出再預覽。索引依 `SketchEntities` 從 1 起算，包含點。參照鍵由本機儲存，跨工作站必須重新確認。未提供舊記錄時只證明本次重接前後的選邊一致。
- 確認後沿用相同參數，附上 `"export":true` 和這次預覽的 `fingerprint`。伺服器重新建立隔離副本、儲存並重開，將鍵綁回 IPT 的原生邊。使用回傳的 `path` 開啟新 IAM，整個目錄一起保留。原檔不會被覆寫。
- 限單一模型狀態、無外部依賴的 IPT、直接實例及組合件平面草圖的關聯投影邊。來源檔上限 32 個，投影上限 256 條。無法區分重複實例、同一曲線涉及多條邊、停用或自適應實例時應先手動檢查。工具不會替斷開關聯的自由曲線猜測來源。

### CAD-03　追查間接參照

用 `inventor_part_tree` 查詢作用中零件，再呼叫 `inventor_part_impact`。

```json
{"document_id":"id","geometry_version":"version","group":"features","name":"Rounded","browser_paths":true,"consumed_inputs":true}
```

依節點 ID 及 `source_document` 判讀同名物件，用 `links` 的 `evidence` 核對每一段來源。搭配 `indirect_routes` 查看其他路徑，再查 `browser_path` 和 `browser_identity_match`。來源文件若未建立瀏覽器，請查 `browser_error`。瀏覽器歸屬和幾何依賴是不同關係。

僅在已存檔且無未存變更的 IPT 啟用 `consumed_inputs`。伺服器在隱藏副本將特徵結束標記移到指定特徵之前，讀取可恢復的選邊並比對特徵身分。遇到未解析、截斷或旁支缺少證據時，不能推論模型沒有其他依賴。每個方向至多列 256 條間接路徑。

### CAD-04　複製原生特徵和獨立修改尺寸

先在獨立、已存檔、單一實體且特徵樹健康的 IPT 使用 `inventor_copy_feature`。下例在新草圖上複製無牙孔。孔心為指定工作平面的草圖座標。

```json
{"document_id":"id","geometry_version":"version","feature":"Pilot","change":{"action":"copy_hole","name":"BoreCopy","plane":"XY","centers_mm":[[20,35],[40,35]]}}
```

複製單組固定半徑圓角或等距倒角時，先查詢目前實體的邊索引，以 `{"action":"copy_edges","name":"RoundCopy","edges":[1]}` 取代 `change`。可指定 `size_mm`，孔則使用 `diameter_mm`。省略時以來源目前值建立獨立尺寸，不會建立與來源相連的公式。

檢查 `reviewed`、`trial_volume_mm3` 和保留項目。提交時附上 `"commit":true` 與預覽的 `fingerprint`。提交只改作用中文件，須另行儲存。重查 `geometry_version`，以副本名稱和 `{"action":"resize","size_mm":8}` 再走一次預覽和提交流程。受公式或其他讀取者控制的尺寸不會被當作可獨立修改的數值。

### CAD-37　對位精度和畫面變動來源

`inventor_visual_trace` 使用 `inventor_visual_baseline` 的 PNG 與 SHA-256。以現有零件正投影視窗比對時，基準影像須為 1280 × 960。影像座標由左上角向右、向下，以像素中心計。畫面檢查點和手動對位點須分開選取，使用 3 至 32 個分散且不共線的穩定位置。

```json
{"before":{"path":"C:/demo/base.png","sha256":"hash"},"after":{"kind":"viewport","document_id":"id","geometry_version":"version","projection_checks":[[0,50,8,240,230],[80,50,8,1040,230],[80,0,8,1040,730]]},"options":{"alignment":{"similarity":{}}},"checkpoints":[[238,229,240,230],[1038,229,1040,230],[1038,729,1040,730]],"max_error_px":0.5,"max_samples":48}
```

`checkpoints` 各列為基準 x、y 和目前 x、y。`projection_checks` 為模型 X、Y、Z（mm）和目前 x、y。先看 `accuracy`，再檢查 `trace` 的投影精度、取樣結果及未命中位置。未指定模型投影檢查點時，射線定位為估計值。可用 `after.kind="png"` 與檔案路徑及雜湊離線驗證對位，此時沒有原生模型對應。命中位置只標示目前可見表面的建立特徵，不能據此斷定是哪一筆操作造成改動。背景、被遮蔽或已移除的面可能無法定位。
