# 建模與組合件操作指南

## 卡扣自動尋路

呼叫 `inventor_snap_fit_path`，使用與手動路徑相同的設計、起點和終點。傳入兩個 `positions` 和 `auto_route`。下面的範例保留原設計和原有行程。

```python
import json
from pathlib import Path

request = json.loads(Path("paths/gap04.json").read_bytes())
request["positions"] = [request["positions"][0], request["positions"][-1]]
request["auto_route"] = {"max_deflection_mm": 3.0}
```

偏移量沿行程單向推進，撓度可增加或減少。預設以 120 等分的行程及 1,200 等分的撓度搜尋。可調整 `offset_steps` 和 `deflection_steps`，上限為 160 和 1,536。演算法以連續區段檢查排除干涉，再把規劃完成的路徑整條重驗。

只有回傳 `routing.waypoints` 時才有可重播的路徑。重播時移除 `auto_route`，將 `positions` 換成這些點。網格搜尋無解表示在目前條件下沒有找到通過檢查的路徑。間隙以指定的懸臂幾何計算，不包含接觸力、摩擦、材料失效及製造公差。

## 卡扣接觸反力

對同一個扣件設計另呼叫 `inventor_snap_fit_check`。下例獨立求扣座在偏移 1 mm 處的平衡位置，彈性模數採範例值 2,000 MPa。

```python
query = {
    "design": request["design"],
    "positions": [],
    "contact": {"offset_mm": 1, "youngs_modulus_mpa": 2000}
}
```

僅在 `contact.status` 為 `single_upper_corner` 時讀取接觸反力。若未指定 `youngs_modulus_mpa`，仍可讀取 `force_over_ei_per_mm2` 和撓度，實際反力與力矩留空。模型假設線彈性、等截面、不可伸長的細長臂，齒端與扣座剛性且無摩擦。只計入單一齒角頂住水平扣座內面時的靜力反力及齒端力臂。另以弧長積分核對接觸高度、端點位置、轉角和力矩。未接觸、其他部位間隙不足或超出幾何假設時可能未解。這項估計不涵蓋插入力、局部接觸壓力、強度與疲勞壽命。

## 偏心孔與斜交孔

對 STEP 或 IPT 呼叫 `inventor_reconstruct_plan`，設 `mode` 為 `turned`，並指定旋轉軸方向。核對 `model.radial_drills` 的孔徑、軸線、偏心距、傾角、交線誤差、切除體積和重心。下例把第 1 孔由 4 mm 改成 5 mm。

```json
{"bores":[{"feature":"CrossBore001","expected_diameter_mm":4,"diameter_mm":5}]}
```

孔需在單一等徑段內，兩個鑽孔的軸向保守區間不得相交。套筒的鑽孔可以貫通內腔或完全避開內腔。與內孔相切、只穿入部分內腔、跨台階或端面的鑽孔不在支援範圍。重建前先查看來源與預期成品的體積，再核對新零件的孔特徵。

## 受約束的組合件掃掠

在既有 IAM 的平面相切線弧路徑上使用 `sweep_route`。多個非直角彎道可獨立設定角度。相鄰接點要保持相切，非相鄰路段的包圍盒重疊時會再檢查實際間距。相交、相切或在計算預算內無法證明分離的路段均會被擋下。請核對 `route_guard`、參與實例與原生鍵，先試算並確認回復，再以新預演確認正式修改。

對綁定實例 3D 曲線的空間掃掠，`inventor_assembly_cut_plan` 另列 `ordered_proxy_chains`。逐一檢查主路徑和導軌的完整曲線順序、方向、極點與長度。單段檢查通過並不保證整條路徑可用。只有 `can_apply` 為真才可進入對應的加工流程。

## 整體凸邊或凹邊圓角

先對單一實體呼叫 `inventor_rule_fillet_plan`。下例為一個完整規則，建立 R2 外圓角。

```json
{"name":"Outside","body":1,"groups":[{"radius_mm":2,"include":[{"side":"convex"}]}]}
```

核對 `eligible`、`can_apply`、`whole_side`、邊數與預演指紋。對同一文件的 `inventor_rule_fillet` 傳入 `geometry_version`，並在 `input` 中提供 `rule` 和 `fingerprint`。重開後可由 `inventor_rule_fillet_saved` 的 `native_sets` 檢查原生選邊模式。

整體模式只支援單實體、單一群組、單一凸邊或凹邊條件及相切等半徑。請省略 `smooth` 或設為 `false`。多重條件或排除邊採明列選邊。若有設定 `expected_edges`，只核對當次建立的邊數，後續原生重建時不以它限制拓撲。專用規則圓角節點與多條件自動重選仍待完成。

## 原生特徵和曲面

- `inventor_native_forms` 讀出 `geometry_version` 後，可帶入 `output_face`，指定 `body`、`face`、`geometry_version` 以及可選的 `creator_hash`。B 樣條支撐面最多讀取 4,096 個控制點。點座標為毫米，權重分開回傳。以零起算時，陣列索引為 `u * dimensions[1] + v`。此網格描述修剪前的 B-rep 支撐面，無法用它寫入 Freeform T-spline 控制籠。程序曲面也可能與輸出的擬合面有差異。
- `inventor_rule_fillet_saved` 會在可讀取時回傳 `native_sets`。查閱目前半徑、全部凸邊、全部凹邊或明列邊集，並與建模時保存的選邊紀錄分開判讀。含排除條件的重選仍需重新評估。
- 使用 `inventor_inspect_nurbs`、`inventor_refine_nurbs` 和 `inventor_edit_nurbs` 操作固定樣條時，須比對原生節點、控制點、權重及端點綁定。固定樣條的範例已驗證實際刪除與移動節點。將第二個控制點的權重改成 1.5 時，曲線誤差超標，兩次變更均已撤銷。控制點樣條有不同的原生介面。保留原節點的形狀逼近不代表實際刪除節點。
- `inventor_body_extrema` 的 `bounds` 會列出 `trim_exclusions`。只有在參數區域規則、其控制網包絡與每條邊的擴大包圍盒都分離、且中心在原生面之外時才可排除。任何一條邊資料缺失時，保留該面上的搜尋區域。材料厚度另需檢查中點和雙向射線的第一個交點。讀取上下界前要核對所選面對、`converged`、未支援面及計算預算。

## 網格分岔與內腔

`inventor_mesh_partition` 預設仍要求分岔配對唯一，並拒絕巢狀材料。只有在已知來源意圖時才使用以下選項。

- `region_faces` 是分組後的原始三角面編號。編號從 1 起算，每個清理後保留的面都需指定一次。一般邊連接的連續面片不可拆開，分岔邊上每組必須恰有兩個相鄰面。每組都會重新核對連通性、方向、開口、閉合及自交。
- `nested_voids: true` 對完全分離的殼體建立包含樹，按深度交替解讀材料與空腔。查看 `material_plan.containment` 的父殼和角色，再核對每個 `bodies` 項目的 `outer`、`subtract` 和淨體積。預演後需原樣重送這些設定，帶上 `fingerprint` 和全部 `fill_loops` 才能取得形狀。
- 每個 `regions[].shape` 都是獨立的正體積殼。若需建立 IPT，可用 `inventor_cage_solid` 分別建立，再用 `inventor_combine` 從外殼扣除其直屬內腔。每次布林運算後都要重新取得實體索引。內腔中的實體島獨立保留。不要將分區編號直接當成 Inventor 的實體編號。

## 驗證

離線測試可使用 `python -B -X utf8 tests/verify_route82.py SERVER.exe --offline`。同樣方式可執行 `verify_contact82.py`、`verify_knots82.py`、`verify_multibend82.py`、`verify_proxy82.py`、`verify_cross82.py`、`verify_trim82.py` 和 `verify_voids82.py`。各腳本的離線範圍不同，部分只驗證建模輸入。實機試驗另需 Inventor 2023 與 pywin32。雙彎道的實機範例使用開發環境的專用 IAM 和 IPT，精簡包不含這兩份檔案。
