# iFeature 尺寸限制與支承面重綁

## 查詢限制並檢查新尺寸

開啟一份可編輯的零件，先用 `inventor_documents` 取作用中文件的 `document_id`。只讀取可信的本機 IDE。下列 `inventor_ifeature_inputs` 範例以 2023 英文公用目錄的長圓沖孔為例，請依實際安裝位置更換路徑。

```json
{"document_id":"id","path":"C:/Users/Public/Documents/Autodesk/Inventor 2023/Catalog/Punches/obround.ide","dimensions":[{"index":3,"expression":"12.7 mm"}]}
```

- 省略 `dimensions` 可先取回每個輸入的 `index`、`kind`、`prompt` 和尺寸的 `limits`。輸入索引由 1 起算，包含定位面等非尺寸項目。`offset` 和 `row_offset` 從 0 起算。
- `limits.kind` 為 `none`、`range` 或 `list`。範圍端點的 `operator` 與 `inclusive` 說明能否等於邊界，缺少的一側為 `null`。清單保留原始 `expressions`。數字欄位 `value_db` 與 `values_db` 使用 Inventor 的資料庫單位，長度為公分、角度為弧度。
- 選填的 `dimensions` 將輸入套用到尚未插入的定義，檢查單位和原生回讀。這個例子會匹配清單內的 `0.50 in`。重複索引、單位不相容、越界或無法唯一匹配都會停止。插入與沖孔時也會檢查既有的尺寸繫結。
- 表格型 IDE 可用 `row` 選取特定資料列。記下資料列、成員與回傳的 `sha256`。實際套用前仍需確認模型能成功重建。

## 更換已放置 iFeature 的支承面

`inventor_rebind_ifeature` 適用於獨立、單一模型狀態的 IPT。先用 `inventor_part_tree` 查出特徵名稱與 `geometry_version`，再用原始 IDE 呼叫 `inventor_ifeature_inputs`。請以實際回傳值取代範例中的識別碼、版本、雜湊、名稱及檔案路徑。

```json
{"document_id":"id","geometry_version":"version","feature":"iFeature1:1","path":"C:/demo/TwoAngle.ide","sha256":"<IDE SHA-256>","support":{"kind":"plane","name":"Work Plane1"}}
```

1. 選擇另一個平行工作平面。基準面可用 `XY`、`XZ` 或 `YZ`。如使用平坦實體面，以 `{"kind":"face","body":1,"index":2}` 取代 `support`，不要傳入 `extend`。需要可辨識、非自我參照且 IDE 允許的支承。不要沿用改版前的面索引。平坦面必須有原生內部名稱、可識別的建立特徵與所屬實體。工具會在試算和提交時重新綁定原始面鍵。若目標面建立在原工作平面上，該平面的相依清單仍可能列出草圖和特徵。
2. 預設沿法向投影原有草圖原點。若指定 `origin_mm`，請輸入新平面上的三維模型座標，單位為 mm。這是草圖原點，可能與最初插入時的定位點不同。預覽會列出原點、位移與是否建立隱藏固定工作點。工作點保留在特徵樹，同一草圖回到同一位置可重用。
3. 核對 `reviewed.template`、`reviewed.placement`、`result.dimensions`、`result.history` 及模型範圍。表格型 IDE 可同時指定 `row` 和 `expected_member` 確認當前資料列。工具核對原生來源路徑、檔案雜湊、各輸入與模型參數鍵，沒有原 IDE 時無法從已放置實例單獨讀取原始尺寸限制。
4. 沿用相同參數，另加 `"commit":true` 和本次預覽的 `fingerprint`。提交會重跑隔離試算，並在作用中文件的交易中核對結果。**提交後仍須另行儲存。** 若要移回，先重查文件識別碼及版本，再針對原支承面重新預覽。

目前限單一平面草圖和可核對的尺寸輸入。非平行或改變座標軸方向的支承、受其他機構驅動的定位點、多草圖、多重定位輸入與鈑金沖孔的重新定位仍須另外處理。單特徵獨立實體會核對剛性平移與體積。多特徵模型會比對試算與實際結果，應另行複核加工意圖和未能推斷關聯的下游幾何。
