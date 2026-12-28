# 多實體非等比縮放與剪切

從已儲存、更新完成的作用中零件 IPT，選取一到十六個實體，一起縮放、剪切並另存成獨立 IPT。可先把 STEP 匯入為不連結的實體。來源可以是混合曲面、帶孔角座或有圓角的旋轉件。輸出保留每個選取實體的形狀與相對配置，建立獨立基礎特徵。原本的特徵樹、材質、顏色及外部關聯不會複製。

## 取得計畫

先執行 `inventor_documents`，取作用中 IPT 的 `document_id`。檢查實體編號，以 `inventor_affine_bodies_plan` 送出下列資料。

```json
{
  "document_id": "active-part-id",
  "bodies": [2, 1],
  "transform": {
    "center_mm": [-3.25, 14, 9],
    "axis": [2, 3, -4],
    "x_direction": [1, 0, 0],
    "factors": [0.65, 1.35, 1.7],
    "shear": [0.23, -0.17, 0.19]
  }
}
```

- 編號從 1 開始，不可重複。回傳陣列沿用選取順序。重開後請用 `output_body` 與 `name` 確認對應。
- 所有實體共用一個世界座標固定點 `center_mm`。局部 Z 軸取 `axis` 方向，將 `x_direction` 投影到垂直於 Z 的平面後得到局部 X 軸。Y 軸為 Z 與 X 的向量積。軸向不可為零或平行。
- `factors` 是沿局部三軸的正倍率。省略 `shear` 可做純縮放。若只要剪切，以 `[1,1,1]` 為倍率。剪切係數為 `[hxy,hxz,hyz]`，乘以原始局部偏移量。

```text
x' = fx x + hxy y + hxz z
y' = fy y + hyz z
z' = fz z
```

以毫米計算，固定點本身不移動。計畫中的 `matrix.linear` 每一列乘上世界座標偏移向量，`matrix.inverse` 可做反向核對。體積倍率為 `fx × fy × fz`。每個實體的預期重心由同一變換算出，合併重心按等密度計算。倍率須介於 0.00001 與 10000 之間。鏡射和數值不穩定的組合會被拒絕。

## 試算與匯出

1. 檢查每個實體的 `volume_mm3`、`expected_volume_mm3` 與 `expected_center_mm`。將計畫回傳的 `fingerprint` 加到原請求的最外層。
2. 呼叫 `inventor_affine_bodies_trial`。工具會暫時啟用專用空白 IPT，讓 Inventor 的 STEP 匯入器只寫入該文件。執行時請勿切換文件或啟動其他命令。完成後核對 `reopened`、`history_verified`、`sources_verified` 和 `rollback_verified`。
3. 以相同參數呼叫 `inventor_affine_bodies_export`。從 `path` 取得新 IPT。若文件、相依檔、範本或變換改變，請重新規劃。新檔沒有 STEP 相依性，可直接移動。

## 驗證與限制

需要可用的 Inventor 2023 STEP 轉換器及沒有幾何或外部參照的公制 IPT 範本。來源相依檔限本機已解析的 IPT、IAM 或 STEP。請先處理遺失、停用或識別碼改變的連結。每個輸入實體須有一個封閉外殼，可含內腔。輸入合計上限 4096 個面，轉換後曲線與曲面合計上限 500000 個控制點。超過限制、缺少必要的邊界資料、特殊緊縮節點格式、非正權重、無法形成有效實體時會停止。

每個實體由 Inventor 提供 [NURBS 替代幾何](https://help.autodesk.com/cloudhelp/2023/ENU/Inventor-API/files/SurfaceBody_AlternateBody.htm)。對有理曲線、曲面及頂點套用同一仿射映射，保留節點與權重，再以臨時 STEP 傳給 Inventor。程序曲面可能經過近似，接縫處可能分割面或邊。結果重開時會檢查原生第 7 級有效性、殼數、體積、重心、相對位置、雙向面上取樣距離和法向。取樣誤差只涵蓋已量測的位置。原生 IPT、交換檔和驗收紀錄可能含個人屬性，請留在本機。
