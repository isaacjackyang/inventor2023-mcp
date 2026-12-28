# 修復擠出輪廓與跨草圖參照

當單向距離擠出失去原來的閉合輪廓，可以用 `inventor_rebind_extrusion` 預演修復。指定原消耗草圖會重新選取該草圖現有的閉合路徑。若指定另一張較早建立的平面草圖，工具會把選取的曲線投影回原消耗草圖，讓擠出保留原本的特徵鍵與深度參數，後續尺寸可由來源草圖控制。

## 預演

先執行 `inventor_status`、`inventor_documents` 及 `inventor_part_tree`，確認目前 IPT 的文件識別碼、幾何版本、擠出名稱和草圖名稱。一旦另存或切換文件，請重新取得識別碼。下例以 5 mm 深度擠出半徑 10 mm 的來源圓，預期修復後的總體積為 500π mm³。

```json
{
  "document_id": "<目前 IPT>",
  "geometry_version": "<目前幾何版本>",
  "feature": "Boss",
  "sketch": "Donor",
  "expected_volume_mm3": 1570.7963267948965
}
```

留意 `reviewed.previous_health`、`reviewed.pending` 及 `reviewed.consumed_sketch`。更新中斷時，Inventor 可能仍顯示上一次成功重建的實體。請以修復後的設計值填寫整份零件的預期實體體積。

預演在私有 IPT 中修改、另存、重開並檢查結果，最後清除試算檔。確認 `result.reopened`、`result.health`、`result.profile_loops`、`result.area_mm2` 和 `result.volume_mm3`。跨草圖時，`result.projections` 將每條投影曲線的 `projected_key` 對應到來源曲線的 `source_key`。同草圖重選時此清單為空。每個輪廓的布林值代表是否加料，內孔應為 `false`。

## 另存或提交

- 要保留原件，將預演傳回的 `identity` 填入原請求的 `expected_identity`，呼叫 `inventor_rebind_extrusion_export`。請省略 `commit`。回傳的 `path` 會指向已重開驗證的 `Repaired.ipt`。
- 要修改作用中的原零件，在原請求加入 `expected_identity` 及 `"commit": true`，再呼叫 `inventor_rebind_extrusion`。工具會重新試算，通過後才在原零件啟動交易。提交不會自動存檔，請檢查結果再儲存。
- 來源、幾何版本、預期體積或 Inventor 復原與重做紀錄改變時，請重新預演。即使模型版本相同，移動尚未被使用的來源曲線也會使舊預演失效。投影曲線是新建的，預演和提交可能取得不同的新鍵。核對關聯時請使用各次結果中的來源鍵與投影鍵。

## 支援範圍

只接受沒有外部檔案參照的獨立 IPT。原擠出可處於不健康或待更新狀態，但仍須能從原輪廓辨識其消耗草圖，且原擠出未被抑制。跨草圖來源須為較早的健康平面草圖。工具不刪除原草圖圖元。來源輪廓最多 128 環、共 4096 段。若來源曲線重複用於不同路徑、投影參照失效或無法可靠辨識材料與孔的對應，修復會停止。

重建後檢查特徵順序與參照鍵、深度參數及方向、草圖關聯、孔的加減料、原生實體有效性與總體積。未解決的下游故障會阻止提交。測試涵蓋遺失圓輪廓的單向擠出、帶通孔的矩形投影、同草圖恢復內孔。外部參照斷裂、原消耗草圖已遺失、對稱或雙向擠出均不在此流程內。
