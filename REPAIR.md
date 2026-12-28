# 同一外殼補面後的自交修復

折返的零件可能刺穿自身，甚至只在補上缺面後才發生相交。`inventor_mesh_repair` 會把相交的三角面分割成小區域，核對每區兩側的整數繞數。繞數為零的空間與正繞數材料之間形成外表。兩側都在材料內的區域會被移除。

1. 先傳入 `input`、`max_perimeter_mm` 和需要的容差。檢查 `repairable`、`blockers`、`warnings`、`cleanup` 以及每一圈 `loops` 的位置和周長。開口可能是設計的一部分。
2. 補面後有交界時，檢查 `preview.winding_review`。每個 `caps` 項目以 `loop_id` 對應原有開口。以下例子是折返段穿過 10 × 10 mm 平面，覆蓋其中 4 × 4 mm。

```json
{
  "loop_id": 1,
  "area_mm2": 100.0,
  "retained_area_mm2": 84.0,
  "buried_area_mm2": 16.0,
  "shared_area_mm2": 0.0,
  "exclusive_area_mm2": 84.0
}
```

3. `retained_area_mm2` 和 `buried_area_mm2` 相加是原補面面積。保留下來的部分又分成與其他同向面重疊的 `shared_area_mm2` 及獨占的 `exclusive_area_mm2`。共享部分已經包含在保留面積裡。若共享面積等於保留面積，補面位置全由既有表面覆蓋。整體外表面積會按重疊層數扣除重複部分。
4. 核對 `max_winding`、`retained_cells`、`buried_cells`、`exterior_area_mm2`、`exterior_volume_mm3` 和 `euler_characteristic`。最後一欄是封閉外殼的頂點數減邊數再加面數。沒有通孔時通常為 2，單一通孔為 0。
5. 確認每個開口都應封閉後，重送原輸入和限制，附上這次預演的 `fingerprint` 與全部 `fill_loops`。結果的 `repair.winding_review` 應與預演相同。要在零件內建立實體，可將 `repair.shape` 交給 `inventor_cage_solid`。升級前的網格修復識別碼須重新預演。網格分區的識別碼維持原版。

工具只輸出通過單一封閉外殼、面積、體積和逐區覆蓋檢查的自交補面結果。任何一圈補面完全埋沒、出現負繞數、近乎平行而無法確認共面、沒有足夠間距可判讀兩側，或超過驗證預算時會拒絕。正繞數擷取最多處理 2,048 個補面後三角面。建成 Inventor 實體前請另查 `triangles_within_native_limit`。此流程檢查輸入三角網格，IPT 表面離散化仍可能有近似誤差。

## 共用邊上的網格分區

先呼叫 `inventor_mesh_partition`，只傳 `input` 和修補限制。工具會先沿每條恰有兩個面的邊找出相連的面片。若多個區域共用一條邊，必須同時檢查所有分岔的面方向和配對。只有一種一致的分區方式時，才會把仍缺一側的面片接合。每個區域在每條分岔邊都必須恰有兩個方向相反的面，或完全不使用該邊。

以雙四角錐與方形套環為例，兩個物件沿同一圈四條邊接觸。每條邊各有四個面，其中兩個屬於套環，另外兩個分屬上、下錐。工具可確認兩片錐面屬於同一個實體，保留套環和中間的通孔。此時回覆包含以下欄位。

```json
{
  "partitionable": true,
  "branch_resolution": {
    "source_components": 3,
    "regions": 2,
    "forced_joins": 1,
    "branch_edges": 4
  }
}
```

1. `branch_resolution` 只在分岔配對讓面片數量減少時出現。核對原有連通片數、最終分區數、合併次數與分岔邊數，並確認 `partitionable` 為真且 `blockers` 是空陣列。
2. 逐區查看 `regions[].source_faces`、`loop_ids` 與 `metrics`。面號從 1 開始，沿用輸入的面順序。清理過程移除的退化面和重複面另列於 `cleanup`。範例中兩區的體積應為 32 和 298.666667 mm³。
3. 確認所有開口都應填補後，以相同輸入和限制再呼叫一次，附上 `fingerprint` 與所有開口的 `fill_loops`。原本就封閉時傳空陣列。回覆會為每區提供一份 `shape`，可分別交給 `inventor_cage_solid` 在獨立的 IPT 建立實體。分區工具本身不修改文件。

如果配對有多解、方向矛盾、材料互相穿透或巢狀，工具會拒絕輸出。焊接和補面也不得新增分岔，或增加原分岔的面數。每次最多檢查 8,192 個清理和補面後的三角面及 64 個輸出區域。搜尋最多深入 48 層，超過搜尋預算仍未證明唯一性就會停止。任意單殼自交與材料歸屬不明的網格仍需另外處理。

## 圓弧分段縫合與內孔保留

當整圓只和一部分圓弧相接、兩側分段角度不同，或圓柱及直線邊同時需要切分，先用 `inventor_import_stitch_plan` 讀取每一段的來源。規劃時會在副本中實際縫合，核對原有邊界和縫合後的開口。

1. 依序呼叫 `inventor_status`、`inventor_documents`。將已儲存、沒有未儲存變更的作用中 IPT 識別碼傳入 `inventor_import_stitch_plan`。需有 2 至 64 片獨立、未連結的匯入曲面基底。
2. 檢查 `split_edges`。每筆列出 `base`、`edge` 及 `points_mm`。圓弧另有 `midpoints_mm`。編號 `piece=i` 的區段從 `points_mm[i-1]` 到 `points_mm[i]`，沿弧長走到一半的位置為 `midpoints_mm[i-1]`。兩段半圓的端點可以完全相同，要用中點區分它們。
3. 局部弧依原生頂點方向排序。整圓的首點取自實際相交的分段端點，末點重複首點，移動整圓的參數起點不會產生多餘的縫。沒有切分的邊仍只列來源基底和邊號。
4. `seams` 和 `unpaired` 分別列出配對與剩餘的來源區段。切分後的 `piece_count` 等於 `2 × seam_count + remaining_edges`。Inventor 可把相鄰的同圓弧合併成整圓。圓弧切分時，`joined_free_edges` 是縫合後實際自由邊數，應以此時的 `openings`、`regions` 和 `patch_loops` 選擇補面。

例如外半徑 6 mm、高 10 mm 的圓柱，側壁由兩片半圓柱組成，底面是一個完整圓盤。3 個基底共有 9 條自由邊，底圓切開後共有 10 段，配成 4 條共縫。剩餘兩段上緣在縫合後成為一個整圓，需補一片面積約 113.0973 mm² 的圓盤。以下為 `inventor_repair_import` 預演輸入，請代入本次的文件識別碼與規劃雜湊。

```json
{
  "document_id": "<作用中零件識別碼>",
  "repair": {
    "kind": "stitch_sheets",
    "expected_bases": 3,
    "expected_seams": 4,
    "plan_sha256": "<規劃回傳的 64 位十六進位字串>",
    "patch_loops": [[1]],
    "max_perimeter_mm": 38,
    "max_total_area_mm2": 114
  },
  "expected_volume_mm3": 1130.9733552923256
}
```

5. 核對 `reviewed.selection` 的補面範圍、`result` 的體積及重開結果。若為空心管，外圈與孔圈必須在同一組，分成兩片圓盤會封死通孔。另存副本時把預演回傳的 `identity` 放入 `expected_identity`，其餘輸入不變，呼叫 `inventor_repair_import_export`。在作用中 IPT 套用時，將同一確認碼與 `"commit": true` 傳給 `inventor_repair_import`，提交後尚未存檔。

圓弧分段會分別核對來源面、未配對區段及補面後的幾何覆蓋。平面可由直線、圓弧與整圓修剪。圓柱面支援平行軸線的直邊與垂直軸線的圓邊。遇到偏移、三片局部共邊、切點跨越縫合公差、任意樣條切分、無法驗證的曲面合併或超過 512 個區段時會拒絕。既有預演與規劃雜湊包含幾何驗證結果，升級後請重新規劃及預演。

## 一條直邊對應多條共縫

使用 `inventor_import_stitch_plan` 檢查多個獨立匯入曲面。當一條長直邊只與另一片曲面的部分邊界重合，或兩側分段位置不同，工具會按來源頂點拆成可分別核對的區段。規劃與預演都在副本中執行。

1. 先呼叫 `inventor_status`、`inventor_documents`，再將作用中且已儲存的 IPT 識別碼傳入規劃工具。文件條件與下方多基底操作相同。
2. 若有切分，`split_edges` 會列出每條邊的 `base`、`edge` 和沿原始起點至終點排列的 `points_mm`。每段的 `piece` 從 1 開始。例如端點高度依序是 10、4、0 mm，則第 1 段從 10 到 4，第 2 段從 4 到 0。完整的邊仍只用基底與邊號表示。
3. `free_edge_count` 是原始自由邊數。`piece_count` 計入所有切分後的區段和未切分的邊，必須等於兩倍的 `seam_count` 加上 `remaining_edges`。每段只會出現在 `seams` 或 `unpaired` 其中一處。若沒有切分，回傳沿用原有的整邊格式。
4. 確認剩餘開口的位置及所需補面。複製 `plan_sha256`、`patch_loops`，用 `base_count` 與 `seam_count` 填寫兩個預期數量後，呼叫 `inventor_repair_import` 預演。不要自行編造分段或重用其他零件的規劃碼。

以下是 10 × 12 × 10 mm 箱體，前壁僅保留下方 4 mm。兩條側邊都在 4 mm 高處切分。6 個基底的 24 條邊分成 26 段，配成 11 條共縫，剩下 4 段圍成 10 × 6 mm 缺面。請以回傳的識別碼和雜湊取代佔位字串。

```json
{
  "document_id": "<作用中零件識別碼>",
  "repair": {
    "kind": "stitch_sheets",
    "expected_bases": 6,
    "expected_seams": 11,
    "plan_sha256": "<規劃回傳的 64 位十六進位字串>",
    "patch_loops": [[1]],
    "max_perimeter_mm": 45,
    "max_total_area_mm2": 61
  },
  "expected_volume_mm3": 1200
}
```

5. 核對 `reviewed.selection`、預演的重開結果、體積和面積。另存副本請以相同輸入加上預演回傳的 `identity` 作為 `expected_identity`，呼叫 `inventor_repair_import_export`。要提交到作用中 IPT，改用 `inventor_repair_import`，帶同一確認碼並加入 `"commit": true`。提交後尚未存檔。

Inventor 可能合併共面的相鄰平面。`source_faces` 與 `joined_faces` 分別記錄來源和初次縫合後面數。預演結果的 `merged_faces` 是全流程淨減少的面數，`merged_patch_faces` 是最後一次縫合時因合併減少的面數。純直邊分段合併時只接受可逐平面核對覆蓋範圍的單圈直邊平面，另檢查原生補面、來源特徵鍵、總面積及體積。三片共用同一段、兩側有間隙、切點歸屬不明或片段短於公差時會拒絕處理。切分後總數最多 512 段。圓弧分段請參閱上方說明。樣條的局部重合尚不支援。

## 多基底匯入曲面縫合

當同一 IPT 的側壁、端面來自不同的匯入特徵時，先檢查哪些邊能完整配對，再決定是否需要補面。零件須已儲存、沒有待更新或未儲存的變更。支援 2 至 64 個未連結的匯入曲面基底，每個基底對應一個工作曲面和一個連通的開放殼層。請勿混入實體、草圖或其他特徵。

1. 依序呼叫 `inventor_status`、`inventor_documents`，將作用中 IPT 的 `document_id` 傳給 `inventor_import_stitch_plan`。它會在暫存副本上試縫，結束後核對原件與復原紀錄。
2. 核對 `feature_keys`、`areas_mm2`、`seams` 及 `unpaired`。每條共縫包含兩個來源邊位址，`base` 和 `edge` 分別為基底順序與該曲面體內的邊號，均從 1 開始。每條完整自由邊或每個切分區段恰好出現一次。工作曲面在瀏覽器中的顯示順序不影響配對。
3. 檢查 `closed_after_stitch` 和 `patch_loops`。已封閉時傳入空陣列，兩項補面上限均可設為 0。如有開口，每組第一個編號為外圈，其後為應保留的孔。比對每圈周長、區域淨面積及孔的位置，確認所有開口都應修補。
4. 用 `inventor_repair_import` 預演。從同一次規劃原樣複製 `plan_sha256`、`patch_loops`，並將 `base_count` 和 `seam_count` 填入對應欄位。自行指定可信的成品體積與補面上限。

下例是四塊側壁組成的 10 × 12 × 10 mm 箱體。四條直立共縫將側壁連起來，另需補上兩個周長各 44 mm、面積各 120 mm² 的端面。請以實際回傳的識別碼與雜湊取代範例中的佔位字串。

```json
{
  "document_id": "<作用中零件識別碼>",
  "repair": {
    "kind": "stitch_sheets",
    "expected_bases": 4,
    "expected_seams": 4,
    "plan_sha256": "<規劃回傳的 64 位十六進位字串>",
    "patch_loops": [[1], [2]],
    "max_perimeter_mm": 45,
    "max_total_area_mm2": 241
  },
  "expected_volume_mm3": 1200
}
```

5. 核對 `reviewed.selection` 與先前的規劃、`result` 的補面數、縫合數、體積及重開結果。另存副本時以相同請求加入 `expected_identity`，填入預演的 `identity`，呼叫 `inventor_repair_import_export`。若要修改目前零件，則帶著該確認碼及 `"commit": true` 呼叫 `inventor_repair_import`。提交後仍需自行存檔。來源、共縫或尺寸有變化時應重新規劃與預演。

最多 8,192 個原始面、512 條自由邊、256 條共縫與 32 個平面補面迴圈。初次縫合公差固定為 0.00001 mm。所有基底必須由可一一配對的共縫連成一體。若有間隙、無法切分的局部重疊、三片共用一邊、無法判定配對或補面需要任意樣條邊界，請先修整來源。成品必須是第 7 級檢查通過的單一封閉實體。體積誤差同時受 0.00001 mm³ 加指定體積的千萬分之一，以及指定體積的 0.01% 兩項上限約束。

## 保留通孔的平面補面

如果同一端面上有外圈和孔，請先查詢補面區域。以下操作使用單一已儲存、未連結、沒有下游特徵的匯入曲面 IPT。曲面須為一個連通殼層。

1. 依序呼叫 `inventor_status` 和 `inventor_documents`，以作用中零件的 `document_id` 呼叫唯讀的 `inventor_import_patch_regions`。
2. 核對 `openings` 內的邊界、座標、單圈面積及周長。每個 `regions` 項目有一個外圈 `outer_id`，以及要保留的內孔 `hole_ids`。`area_mm2` 是該片扣除孔後的面積，`total_area_mm2` 是所有補片淨面積之和。圓弧的 `sweep_rad` 使用弧度。
3. 確認所有缺面都應補齊後，以 `inventor_repair_import` 預演。將查詢傳回的 `opening_count` 填入 `expected_openings`，並原樣複製 `patch_loops`。每組第一個編號代表外圈，後續編號代表要保留的孔。每個編號從 1 起算，恰好出現一次。

以下為高 10 mm 的空心圓筒，外半徑 6 mm、內半徑 3 mm，只有頂面缺失。假設查詢得到外圈 1 和內圈 2。需補的環形面積為 27π mm²，修復後體積為 270π mm³。

```json
{
  "document_id": "<作用中零件識別碼>",
  "repair": {
    "kind": "cap_regions",
    "expected_openings": 2,
    "patch_loops": [[1, 2]],
    "max_perimeter_mm": 38,
    "max_total_area_mm2": 85
  },
  "expected_volume_mm3": 848.230016469244
}
```

4. 比對 `reviewed.selection` 與先前查詢的整份結果，確認補片數、每個孔的歸屬、體積、表面積與重心。另存時，使用同樣的輸入加上 `expected_identity`，填入預演取得的 `identity`，呼叫 `inventor_repair_import_export`。要修改目前的 IPT，另以相同輸入及確認碼加入 `"commit": true` 呼叫 `inventor_repair_import`。提交後仍需另行存檔。
5. 如果同一零件另有盲孔缺少孔底，該孔底的圓會單獨成組。例如 `[[2], [3, 1]]` 表示補上第 2 圈的圓盤，以及外圈 3、內孔 1 的帶孔面。實際編號取決於匯入結果。重新匯入或修改後請重新查詢與預演。

支援 1 至 32 個平面迴圈，包含整圓、直線多邊形與圓弧混合輪廓。共面巢狀圈依包含深度交替判定材料和孔。孔中島會形成另一個補面區域。相切、相交、間隙不足或歸屬不明時會拒絕操作。每區建立一個原生補面，再執行一次縫合。結果必須是單一封閉殼層，保留原曲面幾何，並符合指定體積。這個單基底動作不支援樣條邊界。多基底請使用上方的 `stitch_sheets`。

原有 `inventor_import_openings` 與 `cap_openings` 只接受可各自填滿的開口，仍會拒絕共面內外圈。

## 多開口修補與網格分區

## 在 IPT 上檢查多個開口

呼叫 `inventor_status` 和 `inventor_documents`，取得目前的 `document_id`。使用已存檔且已更新的獨立 IPT，內含一個無外部連結的曲面基底。若匯入 STEP，先確認只有一個工作曲面、一個曲面體和一個連通殼層。

1. 呼叫 `inventor_import_openings`，只傳入 `document_id`。讀取 `openings`，逐圈核對位置、面積、周長與法向。圓弧段附有圓心、半徑、中點及帶正負號的掃掠角（弧度）。法向由邊界走向決定。
2. 確認每一圈都應該補滿。若任何開口要保留，請停止，避免封住設計孔。編號從 1 開始，重新匯入或編輯後須重新查詢。
3. 以 `inventor_repair_import` 預演。下例是長 10 mm 的兩端開放方筒，截面 10 × 12 mm，單圈周長 44 mm，兩端面積合計 240 mm²。

```json
{
  "document_id": "<目前零件識別碼>",
  "repair": {
    "kind": "cap_openings",
    "expected_openings": 2,
    "fill_openings": [1, 2],
    "max_perimeter_mm": 45,
    "max_total_area_mm2": 241
  },
  "expected_volume_mm3": 1200
}
```

4. 比對 `reviewed.selection` 與查詢結果。核對預期體積、封閉性和原基底參考鍵。另存時使用相同輸入並加上 `expected_identity`，填入預演取得的 `identity`，呼叫 `inventor_repair_import_export`。若要修改作用中的零件，另以相同輸入和確認碼，加入 `"commit":true` 呼叫 `inventor_repair_import`。提交不自動儲存。
5. 檢查結果。每一圈產生一個原生補面特徵，最後透過一次縫合建立單一封閉實體。上述方筒共四個特徵，表面積應為 680 mm²。每一圈都必須產生獨立的平面補片。共面的圈須彼此分離，不可相交、相切或相互包含。實體表面積須等於原曲面面積加上所有補片面積。

`cap_openings` 接受 1 至 32 個獨立平面迴圈，總計至多 2,048 條自由邊。每圈可以是一個整圓，或 2 至 256 條直線與圓弧構成的簡單封閉邊界。純直線至少三條。舊有的 `cap` 仍只接受一圈。此流程不會把同心內外圈推定為環形補面，也不接受任意樣條邊界。邊重新分段或無法定位已審查的迴圈時會中止。

## 共邊、共點與交疊的網格

- 只在頂點或邊線相接的獨立零件可使用 `inventor_mesh_partition`。工具沿雙面邊追蹤連通區域，在分岔邊檢查每個區域恰有兩個入射面。需要 2 至 64 個可獨立驗證的區域。巢狀、交疊或無法確定分區的輸入會被拒絕。
- 要將相交材料合併時，使用 `inventor_mesh_repair`。兩個有開口的殼體可先補面，再逐殼驗證並依正繞數擷取材料。若同一個殼體補面後仍自交，請先修正。單一輸出必須封閉，每個參與補面的交疊殼體都要對結果外表面有可驗證的貢獻。

兩個工具都是唯讀，輸入格式相同，確認碼不可互換。以下兩個四面體只有一個共用頂點，不需補面。

```json
{
  "input": {
    "kind": "triangles",
    "triangles_mm": [
      [[0,0,0],[0,10,0],[10,0,0]],
      [[0,0,0],[10,0,0],[0,0,10]],
      [[0,0,0],[0,0,10],[0,10,0]],
      [[10,0,0],[0,10,0],[0,0,10]],
      [[0,0,0],[-10,0,0],[0,-10,0]],
      [[0,0,0],[0,0,-10],[-10,0,0]],
      [[0,0,0],[0,-10,0],[0,0,-10]],
      [[-10,0,0],[0,0,-10],[0,-10,0]]
    ]
  },
  "max_perimeter_mm": 45
}
```

先呼叫 `inventor_mesh_partition`。核對 `partitionable`、`blockers`、`cleanup` 及每個 `regions` 項目的 `source_faces`、`loop_ids` 和 `metrics`。上例每個區域的體積為 1,000/6 mm³。保留完整輸入、補上預覽回傳的 `fingerprint` 和 `"fill_loops":[]`，再呼叫同一工具。

有開口時，`fill_loops` 必須包含所有區域共用編號的每一個迴圈，且不能重複。通過驗證後，每個區域都會附上 `shape`。可分別使用 `inventor_cage_solid` 在新的空白零件建立實體。輸入公差、檔案鎖定和建模限制請見單一網格的修復說明。

## 單一開口及實體補孔

先確認哪些孔需要保留。網格工具只回傳形狀資料。原生工具操作作用中的獨立 IPT，能在不儲存來源的情況下預演、另存或提交。

## 審查網格開口

呼叫 `inventor_mesh_repair`。下例為少了一面的四面體。所有座標均以 mm 表示。

```json
{
  "input": {
    "kind": "triangles",
    "triangles_mm": [
      [[0,0,0],[0,10,0],[10,0,0]],
      [[0,0,0],[10,0,0],[0,0,10]],
      [[0,0,0],[0,0,10],[0,10,0]]
    ]
  },
  "max_perimeter_mm": 45
}
```

1. 檢視 `repairable`、`blockers`、`warnings` 和 `cleanup`。原始三角面從 1 編號。檢查退化面、重複面、翻轉面與實際焊接的點對。
2. 依 `loops` 的座標、周長、平面誤差核對孔位。上例只有一個迴圈，預期體積約 166.667 mm³。若包含設計孔，請停止並分開處理。
3. 保留所有輸入，加入回傳的 `fingerprint` 和 `"fill_loops":[1]` 再呼叫同一工具。所有迴圈須各指定一次，已封閉的輸入請傳空陣列。更動來源或容差後需要重新預覽。
4. 檢查 `repair.metrics` 和 `repair.triangles_within_native_limit`。可將 `repair.shape` 交給 `inventor_cage_solid` 在獨立空白零件建立實體。原生建模上限為 1,024 個三角面。

其他輸入包括本機 STL 或 OBJ（`kind=file`）、控制籠（`shape`）和零件實體的三角化結果（`part`）。檔案可用 `file.expected_sha256` 鎖定，OBJ 多邊形採扇形分割，凹面請先正確三角化。IPT 三角化有近似誤差。未編輯且全為三角面的自訂控制籠可直接診斷開口。

`planarity_mm` 預設 0.001。`weld_mm` 預設 0，若啟用，只接受嚴格小於容差且可唯一配對的邊界點，兩項容差皆為 0 至 1 mm。`max_perimeter_mm` 必須大於 0 且不超過 1,000,000。上限為輸入 16,384 個三角面、補面後 8,192 個三角面、每圈 256 個頂點。自交修復採正繞數擷取，限已閉合且至多 2,048 面。非流形分岔或分離殼體請先核對分區。補面後仍自交時參閱上方的正繞數修復。

## 修補原生 B-rep

以 `inventor_status` 和 `inventor_documents` 取得作用中零件的 `document_id`。須使用已更新、已存檔且無待存變更的獨立 IPT。只接受單一未連結的非參數基底、單一模型狀態，無下游特徵或草圖。請先關閉引用此零件的組合件和工程圖。來源若為 STEP，先匯入、解除連結、儲存 IPT，再重新取得識別碼。

先呼叫 `inventor_repair_import`。這個 10 × 12 × 10 mm 方盒缺少頂面，開口周長為 44 mm。

```json
{
  "document_id": "<目前零件識別碼>",
  "repair": {"kind":"cap","max_perimeter_mm":45},
  "expected_volume_mm3": 1200
}
```

`cap` 只接受單一開口，邊界必須是 3 至 256 條直線構成的簡單平面迴圈，或一個完整圓。工具保留曲面基底，新增原生補面與縫合特徵。平面容差 0.00001 mm，縫合容差 0.001 mm。

對既有實體，先用 `inventor_select_geometry` 或 `inventor_geometry`確認面號。下例假設第 7 面是直徑 6 mm、深 10 mm 的通孔內壁，補孔後外形為 20 × 20 × 10 mm。面號以實際選取為準。

```json
{
  "document_id": "<目前零件識別碼>",
  "repair": {"kind":"heal_faces","faces":[7],"max_area_mm2":190},
  "expected_volume_mm3": 4000
}
```

`heal_faces` 接受 1 至 64 個不重複的正整數面號。工具在私有副本刪除指定面並延伸鄰面，檢查原選面內點已離開新表面，再用修復結果重新定義原始基底。保留的是特徵參考鍵。面的編號、邊和其他拓撲參考都可能變更。

### 決定是否套用

- 預演時省略 `commit` 和 `expected_identity`。檢查 `reviewed.selection` 是目標區域，核對 `result` 內的體積、面積、重心、範圍、面數和閉合性。工具會另存私有副本並重開，要求只有一個封閉實體、單一殼層，且通過 Inventor 第 7 級檢查。
- 另存時，使用相同的三個輸入欄位，加上 `expected_identity` 填入預演的 `identity`，呼叫 `inventor_repair_import_export`。成功時回傳新資料夾和 `Repaired.ipt` 路徑。來源保持不變。
- 提交時，呼叫 `inventor_repair_import`，提供相同輸入、`expected_identity` 和 `"commit":true`。成功後作用中的零件留在未存檔狀態。請更新面號與文件狀態再做下一步。

確認碼綁定檔案內容、模型版本、復原與重做歷程、選取範圍、預期體積，以及私有副本重開後的幾何摘要。摘要採量化、面與邊排序及曲線取樣，無法證明任意自由曲面完全等價。無法唯一辨識補面、面重新分割或驗證不一致時會拒絕。
