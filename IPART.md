# iPart 成員建立與組合件換件

先確認目標成員 IPT 是否已存在。已有健康的連結成員，可直接進入組合件換件流程。若要更換自訂尺寸，先建立另一份成員 IPT，保留共用的原件。

## 取得工廠資料列

更新並儲存工廠 IPT。用 `inventor_documents` 取得作用中文件的 `document_id`，儲存或切換文件後重新確認。以下用 `inventor_ipart_inspect` 讀取第 2 列。

```json
{"source":{"document_id":"id-A"},"row":2}
```

`source` 也可改用 `{"path":"C:/demo/Plate.ipt"}` 透過 Apprentice 讀取已存檔的 IPT。兩種來源擇一。省略 `row` 可先查類型及工廠資料列。指定列時，請保留完整的 `snapshot`，包括檔案雜湊、快取位置與原廠欄位順序。列號及欄號從 1 起算，分頁的 `offset` 從 0 起算。

## 規劃並建立成員

以下將標準工廠 A 的第 2 列和自訂工廠 B 的第 1 列交給 `inventor_ipart_multi_batch_plan`。範例中的 `"<A2>"`、`"<B1>"` 是快照的簡寫，送出前要將含引號的整個值換成各自的 `snapshot` 物件。假設 B 的第 3 欄允許自訂厚度。

```json
{
  "reviews": [
    {"snapshot":"<A2>","request_id":"plate-A-002"},
    {"snapshot":"<B1>","request_id":"plate-B-009","name":"Plate-9mm",
     "overrides":[{"column":3,"value":"9 mm"}]}
  ]
}
```

- 標準成員使用 Inventor 指定的檔名與快取目錄。自訂成員須提供不含副檔名的 `name`，檔案寫入該次請求的輸出目錄。省略 `overrides` 使用原生預設值。若只指定部分自訂欄，其他自訂欄沿用該列的值。核對 `ordered_custom_values`，實際尺寸限制由 Inventor 判定。
- 跨工廠一次可排 2 至 16 筆，至少涉及兩份工廠 IPT，可交錯排列。每家工廠須使用同一版本與快取設定。同一列可用相同快照搭配不同自訂值。每筆 `request_id` 用 8 至 100 個英數字、連字號或底線。識別碼及輸出路徑不得重複，僅改大小寫也會衝突。
- 計畫只檢查輸入、檔案與收據。逐筆查看 `members` 的 `path` 和 `state`。`ready` 待建立，`verified` 可沿用，`blocked` 須先查明 `reason`。請勿覆寫既有成員或刪除鎖檔來重試。

確認 `can_execute` 後，讓所有工廠在 Inventor 中開啟、可見且已更新儲存。將原本的 `reviews` 加上計畫最外層的 `fingerprint`，送給 `inventor_ipart_multi_batch_create`，省略 `document_id`。工具會先核對所有選取列，再依序建立成員，最後嘗試切回原作用中文件。查看 `restored`、`created`、`verified` 與 `complete`。

**中斷後已寫出的檔案仍會保留。** 每筆收據位於輸出根目錄的 `ipart/play-<request_id 的 SHA-256>/`，包含 `fingerprint` 和成功時的 `completed.json`。若 `complete` 為假，查看 `next_item`。先核對檔案與收據，再以原順序的完整清單重新規劃，沿用原識別碼和新指紋。缺收據、成員雜湊改變或同一識別碼對應不同請求時，請先查明原因。

單一工廠可用 `inventor_ipart_batch_plan` 與 `inventor_ipart_batch_create` 處理 1 至 16 筆，建立時另帶作用中工廠的 `document_id`。單筆可直接將一個 `reviews` 內的物件交給 `inventor_ipart_plan`，再用 `inventor_ipart_create` 送出 `document_id`、原物件 `review` 和該次單筆計畫的 `fingerprint`。

## 指定組合件內的換件範圍

啟用已更新儲存的根 IAM，結束編輯命令。各層 IAM 限單一模型狀態，參照文件須已儲存且無待更新項目。先解除抑制並確認連結健康。以 `inventor_ipart_routes_audit` 送出 `{"document_id":"id-IAM"}`，從 `iparts` 複製每層的實例名稱及完整 `path`。記下原 `member.file`、`factory`、`row` 與 `part_number`。

假設左右兩組支架共用一份底板。以下 `inventor_ipart_routes_plan` 只換第一組，使用原標準工廠第 2 列已存在的快取 IPT。

```json
{"document_id":"id-IAM","changes":[
  {"path":["Bracket:1","Plate:1"],"row":2,"expected_part_number":"PL-02"}
]}
```

若要將所有共用該底板 IPT 的位置遷移到另一家工廠，改用下列計畫。請以建立結果中實際的成員路徑取代範例。

```json
{"document_id":"id-IAM","changes":[
  {"path":["Bracket:1","Plate:1"],"all_instances":true,"row":1,
   "factory_file":"C:/demo/ThickPlate.ipt","member_file":"C:/demo/Plate-9mm.ipt"}
]}
```

- 計畫回傳的 `aliases` 列出根 IAM 內所有指向同一份來源 IPT 的路徑，包括重複放置的子組合件。`selected` 列出實際換件範圍。預設只選指定路徑。指定 `"all_instances":true` 才會擴及全部別名。相同料號或同一工廠的其他 IPT 不會因此入選。
- 同廠自訂件須指定另一份現有的 `member_file`。跨廠須同時指定目標 `factory_file` 和 `member_file`。`row` 為目標工廠的列號，可加 `expected_part_number` 核對目標成員實際料號。換件工具不代建缺少的 IPT。
- 每次 1 至 32 筆變更，每條路徑最多 24 層。選取範圍不得重疊。路徑上有陣列元素、自適應、彈性子組合件、替代實例或不支援的 BOM 結構時會停止。

## 試算、匯出與復原

1. 核對計畫中的 `changes`、`occurrences_changed`、`owners` 及來源 `bom`。以同一組 `document_id`、`changes` 加上計畫的 `fingerprint` 呼叫 `inventor_ipart_routes_trial`。受影響的 IAM 所在目錄須可寫入暫存檔。工具在各原檔旁短暫建立工作副本，結束時移除，讓相對參照仍可解析並保留復原紀錄。工具由下往上建立受影響的 IAM 副本，重開後核對成員連結、位置、組合約束與接頭，再移除試算副本。查看 `verified_paths`、`bom_check` 和 `rollback_verified`。
2. 確認結果後，用相同參數呼叫 `inventor_ipart_routes_export`。若來源或計畫已變動，重新檢查並規劃。成功時從 `path` 開啟新根檔 `Switched.iam`。保留整個 `directory` 及外部參照，包括未換件的子組合件、成員和工廠。匯出不會打包所有相依檔。
3. 要回到原設計，可直接開啟原 IAM。若要保留新檔的其他修改，對新根檔重新執行 audit，依原先記下的工廠、成員及列號反向規劃，另行試算和匯出。

**BOM 數量**以原生「僅零件」檢視的 `ItemQuantity` 按元件類型和料號核對。若 `bom_check.parts_only_verified` 為假，請確認是否啟用該檢視。模型資料與結構化檢視顯示各層局部數量。多份 IPT 合併在同一列時，只能確認成員及合計數量，請另查各檔分布。`TotalQuantity` 可能含單位。
