# 工程圖標註

先用 `inventor_documents` 確認作用中的工程圖，再用 `inventor_sheets` 取得實際圖紙名稱和視圖索引。工具一次處理一張作用中圖紙。距離用 mm，圖紙座標從左下角起算。新圖第一次儲存後須重查文件識別碼。下面範例的文件、曲線、尺寸索引和數值都要換成實際查詢結果。

### 1. 補齊正投影尺寸

呼叫 `inventor_auto_dimension`。省略 `views` 即掃描本張圖的視圖，指定時會優先在前面的視圖放置尺寸。

```json
{"document_id":"id","sheet":"Sheet:1","preview":true,"views":[1,2,3],"overall":true,"centers":true,"diameters":true,"radii":true,"steps":false,"max_dimensions":128}
```

- 檢視 `items`、`views`、`skipped` 與 `unclassified_existing`。自動規劃以可見正投影幾何為準。外形以可取得的極點和端點定界，孔心沿模型軸由基線定位。選用 `steps` 可加入直邊階距。預設會標出完整圓的直徑與可辨識圓弧的半徑。
- 以模型來源、投影軸和實際座標判斷相同量測。不同位置的同徑孔仍各有直徑。略過非正投影、局部可見和不支援的曲線。無可用極點的輪廓、孔深、螺紋、特殊加工及無法辨識的既有尺寸須另核對。設計所需的尺寸基準與標註完整性仍由製圖人員確認。
- 改用 `preview:false` 重新計算並建立關聯尺寸。超過上限時整批拒絕，單次最多 256 筆。新增的尺寸會自動避讓既有物件及其他新尺寸，檢查 `result.layout.unresolved`。若沒有要補的尺寸，回傳 `committed:false`。要取回原始模型尺寸，可先執行 `inventor_retrieve_dimensions`。

### 2. 指定孔軸配合

從 `inventor_drawing_dimensions` 讀取 `index`、`type`、`model_value`，對照下例傳給 `inventor_dimension_fits`。線性尺寸類型為 117474560，直徑尺寸為 117475328。範例中的設計值只供測試。

```json
{"document_id":"id","sheet":"Sheet:1","preview":true,"changes":[{"index":7,"expected_type":117475328,"expected_model_value":8,"fit":"H7/g6","style":"stacked"}]}
```

單孔用 `H7`，單軸用 `g6`，大小寫有別。支援 1 至 18 級代號，`linear` 單行為預設，`stacked` 為堆疊。可以附上 `expected_tolerance_type` 或 `expected_fit` 避免誤改既有公差。確認後改成 `preview:false`，最多一次套用 256 筆。原公差會被取代，名義尺寸不變。省略 `changes` 並預覽可列出配合，依 `next_offset` 翻頁。單純代號模式的 `upper`、`lower` 為 null，不從代號推算加工上下差。

### 3. 放置幾何公差框

從 `inventor_curves` 選取對應圖元。把以下參數傳給 `inventor_geometric_tolerances`。範例在一個受控特徵上標示基準 A，再對另一個特徵標註平行度。

```json
{"document_id":"id","sheet":"Sheet:1","preview":true,"frames":[
  {"view_index":3,"curve_index":1,"position_mm":[84,204],"characteristic":"flatness","tolerance_mm":0.05,"datum_identifier":"A"},
  {"view_index":3,"curve_index":3,"position_mm":[84,270],"characteristic":"parallelism","tolerance_mm":0.03,"datums":["A"]}
]}
```

複製預覽的 `total` 至 `expected_total`，各框的 `expected_curve` 回填原請求的對應項目，再改成 `preview:false`。這些欄位可防止重複加入和選錯已變動的圖元。單次可新增 1 至 100 框。只想查詢時，預覽並省略 `frames`。請核對 `attached`、`rows`、`datum_identifier` 及 `unverified_datums`，後者列出無法透過公差框集合確認的基準。

支援直線度、平面度、圓度、圓柱度、線輪廓度、面輪廓度、傾斜度、垂直度、平行度、位置度、同心度、對稱度、圓跳動和全跳動。位置度 `position` 預設採直徑公差帶，`diameter_zone` 可個別指定。引線以 `bends_mm` 指定中繼點。基準參照最多三個，依序傳入。公差框上的基準識別碼由原生屬性建立，獨立的基準符號需另外確認。工具不替設計者選定公差值或基準。

### 4. 排列尺寸、文字和引線

加完公差或更改樣式後，再呼叫 `inventor_arrange_annotations`，預覽並檢查預計移動的位置。

```json
{"document_id":"id","sheet":"Sheet:1","preview":true,"clearance_mm":1.5,"margin_mm":5,"max_shift_mm":60,"keep_out":[{"min":[20,12],"max":[100,30]}]}
```

預設檢查所有可移動的尺寸文字、一般註記與引線註記。可用 `targets` 限定，例如 `[{"kind":"leader","index":1},{"kind":"note","index":2}]`。各集合索引從 1 起算，尺寸用 `dimension`。其餘物件維持固定。預覽的 `layout` 可填入 `expected_layout`，原參數不變並指定 `preview:false`。更新後以 Inventor 實際位置及外框重測。預設 `strict:true` 有未解衝突時回滾，`strict:false` 可保留部分結果並列出 `unresolved`。檢查範圍為可移動項目與周圍物件，固定物件彼此不做全圖碰撞驗證。

避讓會檢查視圖、標題欄、表格、註記與尺寸文字外框、可取得的直尺寸線和原生引線分支。公差框、件號氣球以估算區域保留空間。剖切線、延伸線、曲線尺寸線、其他符號及額外文字可用 `keep_out` 補足範圍。密集標註可能需要調整比例、視圖間距或圖紙大小。最後檢查輸出 PDF。
