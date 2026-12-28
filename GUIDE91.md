# dev.91 建模指南

## 樣條與原生權重（CAD-06）

先用 `inventor_inspect_control_spline` 檢查目標樣條，再把 `document_id`、`sketch`、`spatial`、`index`、`fingerprint` 和完整的 `weights` 陣列交給 `inventor_control_weights_copy`。第一次呼叫只預覽。檢查後用相同輸入再呼叫一次，並把預覽的新指紋放進 `confirm_copy`。權重個數須與極點數相同，每個值介於 0.0001 到 10000 之間。工具會在新資料夾產生 `Weighted.ipt`，保留原檔。全 1 權重可還原非有理曲線。修改驅動尺寸後，求解器仍能移動未被完全約束的控制點。需要固定其位置時，請先補足尺寸與約束。編輯受約束的控制點時，工具也會檢查最終座標是否仍落在指定直線、對應中點或符合指定對稱關係。

輸入限已儲存、無待更新、沒有外部參照的單一模型狀態 Inventor 2023 IPT。原生資料必須能唯一對應所選的樣條。這項功能會讀寫未公開的 IPT 內部格式，只適用於通過格式核對的模型。控制點模式先修改暫存副本，再由 Inventor 強制重建、另存、重開，核對原生幾何、權重、參照鍵及相依。如果一次重建會連帶清掉其他草圖中固定或控制點樣條的有理權重，工具會拒絕輸出。每次驗證都在開檔交易裡開啟隱藏副本，結束時檢查原本的復原與重做紀錄。請在採用副本前檢視下游特徵的設計意圖。

### 固定樣條的兩種輸出

以 `inventor_inspect_nurbs` 取得固定樣條的指紋。將相同的定位欄位與完整權重傳給 `inventor_fixed_weights_copy`，預覽後同樣用 `confirm_copy` 確認。限 4 至 256 個極點、開放、非週期的二次或三次原生固定樣條，且檔內的設計與顯示資料必須能唯一比對。這條操作不能編輯投影、由邊生成、先前附加近似定義或由其他曲線驅動的樣條。

- 預設要求新檔通過強制重建。若求解器刪掉權重，工具會拒絕產出。
- 針對無下游特徵、曲線僅有端點重合關係的獨立草圖，可明確選擇 `snapshot_only=true`，以交換或量測保留原生有理曲線。這個選項須重新預覽，輸出會標記 `rebuild_verified=false`。在 Inventor 2023 中，一般更新、另存及重開可保留這些權重。**手動求解草圖或強制重建可能清除權重並改變曲線。** 請將固定樣條的交換副本留在流程最後一步。需繼續編輯時，請優先選用控制點樣條。

## 組合件掃掠（CAD-28）

針對既有 IAM 草圖，可在 `inventor_assembly_cut_plan` 的 `cut.profile` 選用 `spatial_sweep`。在 `iam_sources.path` 和 `iam_sources.guide` 列出有順序的原生曲線。每項的 `source` 和 `reference_hash` 來自 `inventor_assembly_cut_curves`。相鄰圓弧要共用端點。計畫會核對截面、弧段方向、導軌及參與加工的實例。

如需保留零件的 3D 直線關聯，先在零件的兩個線端建立工作點，分別用零偏移配合約束對接組合件工作點。以投影所得的兩點作為 IAM 線段兩端，將原始 3D 線段與配合約束名稱填入該段的 `via_3d`。這是檢查既有關聯的輸入。下列片段的鍵要換成目前來源的值。

```json
{
  "via_3d": {
    "source": {"occurrence": "Stock:1", "sketch": "Rail3D", "curve": "line", "index": 1},
    "reference_hash": "COPY_SOURCE_REFERENCE_HASH",
    "mates": ["Rail3DAnchor", "Rail3DTip"]
  }
}
```

確認計畫後用 `inventor_assembly_cut_trial` 隔離試算，再用 `inventor_assembly_cut` 提交。修改來源尺寸後，以 `inventor_assembly_sweep_audit` 核對更新後的配方與原始參照。對線段、弧段和投影點必須分別確認幾何與身分。

實測分兩種配置。第一種在不同平面放置兩組相切雙弧，路徑與導軌各接一條由來源 3D 草圖驅動的直線。第二種在垂直的草圖平面設斜導軌，搭配一正一反的 30° 彎道。另以兩個 90° 彎道和橫移 0.25 mm 的斜導軌測試時，角度積分得 180.958933 mm³，Inventor 量得 180.963512 mm³。此組差約 0.004579 mm³，超出實測容許的 0.001 mm³。

要在這個案例維持精度，請將每個 90° 彎道分成 **8 段同圓心的 11.25° 圓弧**，兩側轉向分別為正和負。每一段設原半徑 6 mm，端點依序連接。`segments` 和 `iam_sources.path` 必須與這 16 段原生弧一一對應。保留原本的直線導軌，整體仍是單一掃掠。試算及提交誤差約 0.000071 mm³。導軌橫移由 0.25 改到 0.75 mm 並重開，體積誤差約 0.000059 mm³。只分四段時，實體量測合格，但試算回傳的誤差約 0.001034 mm³。工具不會擅自拆分使用者提供的曲線。

## 原位加工（CAD-29）

`inventor_assembly_cut_edit_plan` 的 `source` 使用 `kind=active`、目前的 `document_id` 以及 `target`。檢查輸出後，在同一個組合件上把 `target`、`document_id`、`change` 與新計畫回傳的 `fingerprint` 交給 `inventor_assembly_cut_edit_trial` 試算。在確認復原後才用 `inventor_assembly_cut_edit` 套用。換檔、重開或變更幾何後請重新檢查。

旋轉面終止可使用 `change.kind=revolve_planes`。下例在既有的「從／到」旋轉切除上，同時改變起、迄兩個工作平面的位置。角度以草圖軸線起點到終點為正軸，截面重心的徑向為 0°。只用「到」終止的特徵省略 `from_deg`。角度介於 −90° 和 90° 之間，終止角為正且大於起始角。

```json
{
  "kind": "revolve_planes",
  "from_deg": -15,
  "to_deg": 75,
  "geometry_version": "COPY_CURRENT_MODEL_GEOMETRY_VERSION"
}
```

這個操作會直接轉動原工作平面。必須是包含旋轉軸線、由目標特徵單獨使用、無外部約束的組合件平面。保留原生面終止、截面、軸及參與實例，拒絕共用、偏離軸線或不明確的平面。一般零件面、原生角度參數與面終止的輸入不可互換。

對既有的 IAM 掃掠使用 `change.kind=sweep_route`，可在一次編輯中列出主路徑和導軌各自的 `segment` 與 `radius_mm`。兩個清單的段號都從 1 開始。下例假定主路徑和導軌位於兩個平行平面，每邊有兩個相切彎道和末端直線。若希望一起調整兩段半徑和末端長度，可以用以下的 `change`。

```json
{
  "kind": "sweep_route",
  "path": [{"segment": 1, "radius_mm": 5}, {"segment": 2, "radius_mm": 8}, {"segment": 3, "length_mm": 7}],
  "guide": [{"segment": 1, "radius_mm": 5}, {"segment": 2, "radius_mm": 8}, {"segment": 3, "length_mm": 7}]
}
```

若為既有的雙角度特徵，`change.kind=revolve` 使用 `extent.angle_deg` 及 `extent.opposite_deg`。雙向的第二個原生參數可能回報與第一個參數相同的建立方向。工具會按特徵的雙向旗標解讀並核對兩個參數各自的鍵。部分 IAM 僅在組合件參數表列出第一個角度。第二個角度使用原特徵的 `ExtentTwo.Angle`，核對同一份文件、健康狀態、相依與原生鍵，並拒絕名稱衝突。可在 `angle_guard.angles` 讀取每個角度的 `listed` 欄位。

## 曲面與厚度（CAD-41）

對已儲存的 IPT 呼叫 `inventor_body_extrema`，同時檢查不同面與同面的可能壁厚。下例使用第一個實體，距離為 mm，曲率為 mm⁻¹。

```json
{
  "source": {"path": "CurvedRib.ipt"},
  "body": 1,
  "chord_mm": 0.1,
  "probes_per_face": 0,
  "bounds": {"native_fallback": true, "include_same_face": true}
}
```

將 `source.path` 換成實際本機完整路徑。精確掃掠求值適用於可唯一辨識的 Inventor 2023 ASM 直線截面、非有理三次路徑和方向導引曲線。當擬合支撐面與原生求值不同時，會先比對原始記錄中的階數、節點、權重和控制點，分段核對位置、一階與二階偏導及主曲率，再用區間算術求曲面和法向的界限。可在 `native_fallback.sweep` 查閱驗證與細分資料。被拒絕的擬合面會另外列入 `rejected_carriers`。

距離下界以完整三角形投影求得，扣除兩側弦高。實心壁厚另檢查材料中點及兩向首個交點。找不到原始曲線、證據不足或預算不足時，請依各結果的 `converged` 及上下界判讀。勿把單側界限當成精確極值。

## 重現測試

使用 Windows x64 與 Inventor 2023。先建置，再將各命令中的 SERVER 替換為產生的執行檔路徑。原生測試需 pywin32 及空閒的 Inventor 桌面。每次使用新的資料夾。若有一個未修改、未存檔的空白零件，可明確加上 `--allow-blank`。每次只跑一個桌面測試。以相同的執行檔和 `--saved` 加上原測試資料夾可複查紀錄。

```powershell
cargo build --release --locked
python -B tests/verify_weights91.py SERVER --live target/weights91/Run1
python -B tests/verify_fixed91.py SERVER --live target/fixed91/Run1
python -B tests/verify_rails91.py SERVER --live target/rails91/Run1
python -B tests/verify_oblique91.py SERVER --live target/oblique91/Run1
python -B tests/verify_stops91.py SERVER --live target/stops91/Run1
python -B tests/verify_twinarc91.py SERVER --live target/twinarc91/Run1
python -B tests/verify_bounds91.py SERVER --offline
```

`verify_oblique91.py` 可加上 `--quarter` 使用 90° 彎道，資料夾要改為 `target/quarter91/Run1`。使用 `--split` 時，每個 90° 彎道切分成八段 11.25° 弧，資料夾改為 `target/split91/Run1`。各變體重驗收據時須加上建立時的同一個選項。

`verify_stops91.py` 預設測試兩個終止工作平面。加上 `--single` 可測單面終止，`--symmetric` 可測對稱角度。`--asymmetric` 使用原生編輯介面建立雙角度。只在本輪測試新建的 `Machining.iam` 內，編輯 `RadialPocket`，保持第一個方向不變，選擇不對稱雙向，填入 40° 與 10°。按確定並結束編輯，待兩個實例恢復後，在本輪目錄新增空檔 `angles.ready`。程式會另行存檔、重開並測試。每個案例需不同的執行目錄。

若有原專案的 CurvedRib 測件，可用 `python -B tests/verify_bounds91.py SERVER --apprentice FILE` 唯讀重跑。測試以雜湊確認測件。精簡原始碼包不含 Inventor 零件或組合檔。
