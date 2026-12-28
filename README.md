# Inventor 2023 MCP

在 Windows 上透過 MCP 的標準輸入輸出（stdio）操作 Autodesk Inventor 2023。伺服器以 Rust 實作，透過本機 COM 連接 Inventor。此版本為 `0.10.2-dev.91`，提供 [400 個工具與輸入規格](tools.json)。

| 工作 | 功能 |
| --- | --- |
| 零件 IPT | 草圖、拘束、參數與特徵建模、鈑金、幾何檢查 |
| 組合件 IAM | 放置元件、組合拘束、運動與干涉檢查 |
| 工程圖 | 建立視圖、自動標註尺寸、設定孔軸配合與幾何公差、排列標註。詳見[工程圖指南](DRAWING.md) |
| 輸出 | 依文件類型輸出原生檔、STEP、STL、PDF、DWG、DXF 或 PNG |

## 本版建模指南

[非均勻樣條權重、組合件多弧掃掠、旋轉終止面及曲率與厚度量測](GUIDE91.md)說明本版適用範圍與測試方式。

## dev.90

[跨特徵樣條、塑膠件、加工辨識、組合件掃掠、自由形體與曲面修復](GUIDE90.md)說明本版適用範圍與測試方式。

## dev.89

[共用樣條參數、局部切入內肩、近零曲率與相接開口](GUIDE89.md)說明本版適用範圍與測試方式。

## dev.88

[樣條與塑膠件公式、跨肩內孔、組合掃掠截面、自由造型選取、傾斜環面與分岔補洞](GUIDE88.md)說明本版適用範圍與測試方式。

## dev.87

[受約束樣條、塑膠件尺寸、掃掠導軌、跨肩內孔、內側環面與分岔補洞](GUIDE87.md)說明本版適用範圍與測試方式。

## dev.86

[控制點約束、連續相切弧、跨軸肩鑽孔、曲率、材料島與原生編輯器](GUIDE86.md)說明本版適用範圍與測試方式。

## dev.85

[原生規則圓角、導軌重算、有理曲面與環狀彎管](GUIDE85.md)說明本版適用範圍與測試方式。

## dev.84

[保留接地控制點、卡扣往返行程、跨肩面鑽孔、相接圓弧與巢狀分區](GUIDE84.md)說明適用條件與測試方式。

## dev.83

[樣條節點、圓角、塑膠件、鑽孔、組合掃掠、曲面與網格](GUIDE83.md)說明新增欄位、限制與驗證方法。

## 先前版本

[卡扣、軸孔、掃掠、曲面和空腔](GUIDE82.md)包括適用條件、預演欄位及測試執行方式。

## 網格與匯入實體修復

[修復指南](REPAIR.md)說明如何核對分岔配對並分離共邊或共點的網格、逐圈核對補面後自交的網格與外露面積、縫合多個獨立匯入曲面、配對兩側分段位置不同的直邊與圓弧、補齊缺面並保留通孔，以及在原匯入實體修補指定面。包含幾何驗證與另存副本的範例。

## 修復擠出輪廓

[修復操作指南](REBIND.md)包含原草圖重選、跨草圖投影、隔離預演、匯出修復副本與提交。修復後保留原擠出和驅動距離。使用上游草圖時，投影會跟隨來源尺寸更新。

## 混合實體縮放

[多實體縮放與剪切](AFFINE.md)說明如何讓已儲存 IPT 中的多個實體共用固定點及局部軸向，並另存成獨立 IPT。支援斜向非等比縮放和三向剪切，包含帶圓角的軸與有孔角座。

## iPart 工廠與成員

[換列操作指南](IPART.md)說明跨工廠建立標準和自訂成員、檢查共用路徑與料號、試算並匯出新的組合件。請保留原始成員、工廠及其他外部參照。

## iFeature 尺寸限制與重綁

[操作說明](IFEATURE.md)包含查詢尺寸上下限及清單、核對單位、在隔離副本預覽與重新指定支承面。重綁要求可能需要較長時間，預設等候 600 秒。調整 `INVENTOR_MCP_TIMEOUT_SECONDS` 也會影響其他操作。

## 參照與特徵編輯

[操作說明](FEATURES.md)涵蓋跨檔投影修復、間接依賴、特徵複製及畫面對位。複製和改尺寸先做隔離試算。跨檔修復會建立新的 IAM 和 IPT 副本。

## 建置

使用 Windows x64、Rust stable 的 MSVC 工具鏈及 Visual Studio C++ 建置工具。在專案根目錄開啟 PowerShell，執行下列指令。列出工具時無須開啟 Inventor。

```powershell
cargo build --release --locked
$exe = (Resolve-Path .\target\release\inventor2023-mcp.exe).Path
& $exe --tools-json
```

## 連接 MCP 客戶端

在支援 stdio 的客戶端中，將啟動指令設為上述執行檔的完整路徑。以 Codex CLI 為例，在同一個 PowerShell 視窗中執行一次註冊指令。

```powershell
$output = Join-Path (Get-Location).Path 'exports'
codex mcp add inventor2023 --env "INVENTOR_MCP_OUTPUT=$output" -- $exe
codex mcp get inventor2023
```

1. 執行建模或編輯前，先在同一個 Windows 工作階段開啟已授權的 Inventor 2023。伺服器不會自動啟動或關閉 Inventor。
2. 呼叫 `inventor_status` 確認連線，再用 `inventor_documents` 查詢文件，將取得的 `document_id` 傳給 `inventor_inspect`。切換文件或首次儲存原生檔後，請重查識別碼。
3. 距離以毫米表示，角度以度表示，工程圖座標原點在圖紙左下角。參閱 [JSON 參數範例](examples/)與[路徑範例](paths/)。使用前請核對目前文件的名稱、識別碼與索引。
4. 先在副本上操作。支援 `preview` 的工具可先預覽。若要求逾時，Inventor 仍可能在執行，請先檢查文件現況再決定是否重試。

輸出目錄由 `INVENTOR_MCP_OUTPUT` 指定，預設為執行檔旁的 `exports`。IAM 和工程圖可能引用其他檔案，請保留來源模型。檔案屬性、標題欄、工具回覆與日誌可能含作者或本機路徑，分享前請逐一檢查。

## 驗證

```powershell
cargo fmt --all --check
cargo test --locked -- --skip live_ --test-threads=1
.\check-interop.ps1
```

`check-interop.ps1` 會讀取已安裝的 Inventor 2023 Interop 組件。部分測試需要 Apprentice、範本或已啟動的 Inventor，預設會略過。倉庫僅附通用 JSON 測試資料，未附本機 CAD 檔、依賴這些檔案的測試或執行紀錄。

### 工程圖實機驗證

需要 Python 3.11 以上、`pywin32`、ISO 工程圖範本與已啟動的 Inventor。先儲存並關閉其他文件。下列指令會在全新目錄建立測試零件和工程圖，再核對儲存結果。若範本不在預設位置，請在第一個指令加上 `--template` 和 ISO.idw 的完整路徑。

```powershell
python -B -X utf8 tests/verify_drawing68.py $exe --live target/drawing-test --rounded
python -B -X utf8 tests/verify_drawing68.py $exe --saved target/drawing-test
```

### 參照與畫面追蹤驗證

在 Windows x64、Inventor 2023 和安裝 Python 3.11 以上、pywin32、Pillow、NumPy 的環境執行。請先儲存並關閉其他文件，結束互動指令與監看，依序執行。下列實機指令會建立新的測件目錄，重跑時要換全新的目錄。測件與輸出含原生檔案屬性、路徑和參照快取，請保留在本機。

```powershell
$exe = (Resolve-Path target/release/inventor2023-mcp.exe).Path
python -B -u -X utf8 tests/verify_projection69.py $exe --live target/projection69
python -B -u -X utf8 tests/verify_trace69.py $exe --live target/trace69
python -B -u -X utf8 tests/verify_copy69.py $exe --live target/copy69 --out target/copy69-proof
python -B -u -X utf8 tests/verify_visual69.py $exe --live target/visual69
```

改用 `--saved` 加上各自的輸出目錄即可重驗既有紀錄，複製測試重驗時省略 `--out`。重驗不會重跑原生編輯。畫面測試省略模式時只執行合成圖驗證。

| 項目 | 驗收方法 |
|---|---|
| CAD-02 | 先捕捉組合件草圖的四條投影邊，再移動並改名來源，加入同名異檔及同源副本。拒絕錯誤身分、鍵、缺項及過期預覽。將厚度改為 14 mm，重接後再在輸出副本改成 18 mm，重開後量測兩條厚度及兩條 40 mm 邊，重新綁定原始邊鍵並核對來源雜湊。 |
| CAD-03 | 來源和衍生零件各有同名草圖。檢查間接路徑、原生瀏覽器節點、孔口圓角被消耗的選邊與來源面。隱藏副本回復後再比較文件和版本狀態。 |
| CAD-04 | 複製有下游陣列的孔、單組圓角和等距倒角。逐次變更副本尺寸、儲存、重開及還原。比對既有特徵鍵、孔陣列種子、尺寸與解析體積。過期預覽與錯誤類型須被拒絕。 |
| CAD-37 | 用合成 PNG 驗證次像素對位。實機對照只有相機移動及同時改變孔徑的結果，包含穩定區、變更區和故意給錯的投影檢查點。比對輪廓和射線命中表面。 |

### iFeature 實機驗證

確認沒有開啟的 Inventor 文件。請自備可信的 TwoAngle.ide。測件為內外半徑 10 與 30 mm、長 40 mm 的環形扇區，依序提供草圖定位面、45 度的 d1 和 120 度的 d0。兩個角度均無尺寸限制。其餘測件取自 Inventor 2023 公用 Catalog。測試只在全新的工作目錄內儲存試作零件。重驗紀錄時請沿用原執行檔。

```powershell
python -B -X utf8 tests/verify_ifeature70.py $exe --live target/ifeature70 --ide C:/demo/TwoAngle.ide
python -B -X utf8 tests/verify_ifeature70.py $exe --saved target/ifeature70
```

### iPart 實機驗證

在已啟動、沒有開啟文件的 Inventor 2023 中依序執行。需要桌面版 Excel、原廠公制英文範本、Python 3.11 以上和 pywin32。測件產生程式會操作新建工廠的內嵌工作表，建立零件與組合件。請將原生檔、工作目錄和驗收紀錄留在本機。

```powershell
$exe = (Resolve-Path target/release/inventor2023-mcp.exe).Path
python -B -u -X utf8 tests/verify_ipart_multi71.py $exe --live
if ($LASTEXITCODE) { throw "Multiple factory check failed" }
$trial = python -B -X utf8 tests/ipart_fixture71.py --live --stage all | ConvertFrom-Json
if ($LASTEXITCODE -or !$trial.passed) { throw 'Fixture creation failed' }
$dir = Join-Path target/ipart71 $trial.directory
python -B -u -X utf8 tests/verify_ipart_routes71.py $exe --live target/ipart71/routes-run --fixture $dir
if ($LASTEXITCODE) { throw "Assembly verification failed" }
```

每次實機驗證使用新的輸出目錄。若只要確認上次結果，將兩個驗收程式的 `--live` 改為 `--saved` 並指定各自的驗收目錄，保留 `--fixture $dir` 以核對所有實體來源。無須重建測件。

### 多實體仿射實機驗收

需要 Windows 版 Python 3.11 以上、pywin32、已開啟的 Inventor Professional 2023、英文公制零件範本以及 STEP 轉換器。獨立量測使用 FreeCAD 1.1 內附的 Python 與 Open CASCADE。先存檔並關閉工作文件，結束其他命令和監看。測試期間請勿切換文件。每輪使用新目錄，原生檔、STEP 及驗收紀錄請留在本機。

```powershell
$exe = (Resolve-Path target/release/inventor2023-mcp.exe).Path
$fc = Join-Path $env:ProgramFiles 'FreeCAD 1.1/bin/python.exe'
$tag = [guid]::NewGuid().ToString('N')
$dir = "target/affine72/$tag"
$fixture = "$dir.step"
New-Item -ItemType Directory -Path target/affine72 -Force | Out-Null
& $fc -B -I -X utf8 tests/oracle72.py make $fixture
if ($LASTEXITCODE) { throw 'Fixture generation failed' }
python -B -u -X utf8 tests/verify_affine72.py $exe --live $dir --fixture $fixture
if ($LASTEXITCODE) { throw 'Inventor verification failed' }
& $fc -B -I -X utf8 tests/oracle72.py verify-run $dir --grid 7 --report "$dir-occt.json"
if ($LASTEXITCODE) { throw 'Independent STEP verification failed' }
```

測件含兩端帶圓角的軸與有通孔的圓角座。兩組都使用斜向局部軸、非原點固定點與三個不同倍率，其中一組加入三向剪切。試算與匯出會重開 IPT，檢查實體、來源檔案、復原紀錄及桌面。獨立驗證時由 Inventor 再次開啟匯出檔並另存 STEP，供 Open CASCADE 核對封閉實體、體積、重心、相對位置和雙向曲面與邊線取樣。

離線複驗可把 `--live` 換成 `--saved`，沿用原執行檔、目錄與測件。再次執行 `verify-run` 時，請為報告選用新檔名。

### 擠出輪廓修復實機驗收

需要 Windows 版 Python 3.11 以上、pywin32、Inventor Professional 2023 及英文公制零件範本。請先存檔並關閉工作文件，結束其他命令和監看，保持 Inventor 空閒。兩套驗收請依序執行。測試會新建專用測件並刻意破壞其擠出輪廓，原生 IPT 與紀錄僅供本機使用。

```powershell
$exe = (Resolve-Path target/release/inventor2023-mcp.exe).Path
$tag = [guid]::NewGuid().ToString('N')
python -B -u -X utf8 tests/verify_rebind73.py $exe --live "target/repair73/fault-$tag"
if ($LASTEXITCODE) { throw 'Broken extrusion verification failed' }
python -B -u -X utf8 tests/verify_rebind_paths73.py $exe --live "target/repair73/paths-$tag"
if ($LASTEXITCODE) { throw 'Profile path verification failed' }
```

第一組在原擠出失效且沒有有效實體時，測試預演、匯出副本與提交。兩個結果分別重開，改來源圓半徑後再存檔重開，核對特徵鍵、深度參數、投影關聯和體積。第二組檢查尚未成功更新、仍保留舊實體的零件，並測試跨草圖保留矩形內孔及同草圖重選。重驗已保存的紀錄時，把 `--live` 改為 `--saved`，沿用原本的執行檔與兩個目錄。

### CAD-42 網格與原生修補驗收

在專案根目錄以 Windows PowerShell 執行。網格離線測試只需 Python 3.11 以上版本與已編譯的 MCP。實機測試另需 pywin32、Inventor 2023、英文公制標準範本，以及能載入 FreeCAD 和 Part 的 Python。請把範例的 FreeCAD 路徑換成實際位置。

```powershell
$server = 'target/release/inventor2023-mcp.exe'
python -B -X utf8 tests/verify_mesh74.py $server --offline
& 'C:/Program Files/FreeCAD 1.1/bin/python.exe' -B -I tests/fixture74.py target/repair74/fixtures
python -B -X utf8 tests/verify_mesh74.py $server --live target/repair74/mesh
python -B -X utf8 tests/verify_import74.py $server --live target/repair74/native
python -B -X utf8 tests/verify_mesh74.py $server --saved target/repair74/mesh
python -B -X utf8 tests/verify_import74.py $server --saved target/repair74/native
```

實機測試依序執行，過程中請勿操作 Inventor。預設要求沒有開啟文件，若只有一份全新且未編輯的空白 IPT，可明確加入 `--allow-blank`。每次執行使用新資料夾，既有 fixtures 可沿用。測試紀錄與 CAD 檔含本機資料，請保留在本機。

核對三個網格實體的體積依序為 1,000、720 和 1,790 mm³。匯入的缺面方盒、缺面圓柱及帶孔基座修復後應為 1,200、360π、4,000 mm³。另驗拒絕不合格的來源、容差與過期確認碼，核對預演不改來源、復原紀錄、特徵鍵及提交和匯出檔重開後的幾何。

### CAD-42 多開口修補與網格分區驗收

在 Windows 專案根目錄執行。離線測試使用 Python 3.11 以上版本及已建置的伺服器。實機測試需 pywin32、Inventor 2023、英文公制範本，以及可載入 FreeCAD 和 Part 的 Python。以下為範例路徑。

```powershell
$server = 'target/release/inventor2023-mcp.exe'
python -B tests/verify_partition75.py $server --offline
& 'C:/Program Files/FreeCAD 1.1/bin/python.exe' -B -I tests/fixture75.py target/repair75/fixtures
python -B -u tests/verify_openings75.py $server --live target/repair75/openings
python -B -u tests/verify_partition75.py $server --live target/repair75/partition
python -B tests/verify_openings75.py $server --saved target/repair75/openings
python -B tests/verify_partition75.py $server --saved target/repair75/partition
```

每個實機案例使用新目錄，既有 fixtures 可沿用。先關閉所有文件，依序執行，測試期間讓 Inventor 保持閒置。若只有一份全新且未修改的空白 IPT，可明確加入 `--allow-blank`。請勿上傳測件及原始驗證紀錄。

核對三組 STEP 雙開口測件的六個端面、兩個原生補面、一個縫合、基底特徵鍵，以及匯出和提交另存後的體積。另驗網格共邊分區的兩個獨立實體，以及補面後擷取交疊材料的單一實體。每件均須重開並通過第 7 級有效性檢查。

### CAD-42 環形與多孔補面驗收

在 Windows 上使用 Inventor 2023、公制英文範本、Python 3.11 以上、pywin32 及可載入 FreeCAD、Part 的 Python 環境。請關閉其他文件並保持 Inventor 閒置。若只開著全新且未修改的空白 IPT，可在實機指令加入 `--allow-blank`。

```powershell
$server = 'target/release/inventor2023-mcp.exe'
& 'C:/Program Files/FreeCAD 1.1/bin/python.exe' -B -I tests/fixture76.py target/repair76/fixtures
python -B -X utf8 -u tests/verify_regions76.py $server --live target/repair76/regions
python -B -X utf8 tests/verify_regions76.py $server --saved target/repair76/regions
```

首次執行請建立測件，重跑時沿用既有測件並指定新的實機目錄。依序驗證空心管、通孔加盲孔、雙通孔板及帶孔長槽。逐件比較查詢與預演的分區、淨面積、外圈及孔的位置、個數與直徑。核對匯出和提交另存的檔案重開後通過第 7 級檢查。驗收紀錄與測件應留在本機。

### CAD-42 多基底縫合驗收

使用 Inventor 2023、公制英文範本、Python 3.11 以上、pywin32 及含 FreeCAD、Part 的 Python 環境。讓 Inventor 保持閒置，先關閉其他文件。若僅開啟一份全新且未修改的空白 IPT，可在實機指令加入 `--allow-blank`。依序執行下列指令。

```powershell
$server = 'target/release/inventor2023-mcp.exe'
& 'C:/Program Files/FreeCAD 1.1/bin/python.exe' -B -I tests/fixture77.py target/repair77/fixtures
python -B -X utf8 -u tests/verify_stitch77.py $server --live target/repair77/stitch
python -B -X utf8 tests/verify_stitch77.py $server --saved target/repair77/stitch
```

初次執行產生 22 份單面 STEP，重跑可沿用這些測件並指定新的實機目錄。四側壁、六面箱體、圓筒及空心管分別驗證雙補面、純縫合、圓形補面與環形補面。核對基底特徵鍵、共縫、剩餘自由邊、原始面幾何及孔徑，重開匯出和提交另存的兩份成品。另以 0.01 mm 間隙及三片共邊驗證拒絕時不改動來源與桌面。測件及驗收紀錄請留在本機。

### CAD-42 直線分段共縫驗收

使用 Inventor 2023、公制英文範本、Python 3.11 以上、pywin32 及含 FreeCAD、Part 的 Python 環境。測試期間請讓 Inventor 閒置並關閉其他文件。若只開啟全新且未修改的空白 IPT，可在實機指令加入 `--allow-blank`。

```powershell
$server = 'target/release/inventor2023-mcp.exe'
& 'C:/Program Files/FreeCAD 1.1/bin/python.exe' -B -I tests/fixture78.py target/repair78/fixtures
python -B -X utf8 -u tests/verify_segments78.py $server --live target/repair78/segments
python -B -X utf8 tests/verify_segments78.py $server --saved target/repair78/segments
```

首次產生 32 份單面 STEP。重跑時沿用測件並指定新的實機目錄。獨立讀取每條來源邊的位置與方向，比對切分點、配對、未配對區段及補面範圍。分別驗證前壁缺面、交錯分片、七片封閉箱體及五片側壁。對每件重開匯出和提交另存的 IPT，逐面核對六個矩形的位置及尺寸。另驗證三片局部共邊和偏移 0.01 mm 時不改動來源。請讓測件及驗收紀錄留在本機。

### CAD-42 圓弧分段共縫驗收

使用 Inventor 2023、公制英文範本、Python 3.11 以上、pywin32 和帶有 FreeCAD、Part 的 Python。先在離線環境驗證邊界資料與產生單面 STEP。實機測試期間請讓 Inventor 閒置並關閉其他文件。若只有一份全新且未修改的空白 IPT，可在實機指令加入 `--allow-blank`。

```powershell
$server = 'target/release/inventor2023-mcp.exe'
python -B -X utf8 tests/inspect79.py --offline
& 'C:/Program Files/FreeCAD 1.1/bin/python.exe' -B -I tests/fixture79.py target/repair79/fixtures
python -B -X utf8 -u tests/verify_arcs79.py $server --live target/repair79/arcs
python -B -X utf8 tests/verify_arcs79.py $server --saved target/repair79/arcs
```

首次產生 36 份單面 STEP。重跑可沿用先前的測件，實機目錄需換新名稱。程式從原生邊讀取圓心、半徑、方向、起終點、弧長和中點，將來源順序對應回測件設計。包含半圓柱、封閉圓柱、分片底盤、半圓缺面、長短弧、跨零度交錯弧、空心管、直線與整圓共同切分。再測試局部三片共邊與偏移 0.01 mm。驗收會逐件核對另存與匯出兩份 IPT 的特徵鍵、孔圈、體積、面積和重心。測件和實機紀錄留在本機。

### CAD-42 共用邊上的網格分區

從專案根目錄執行。離線測試以數值三角面驗證七種分區和十種不安全輸入，並重讀封閉及補面兩種案例的幾何回覆。實機測試需要 Inventor 2023、英文公制標準零件範本和 pywin32。請用空白工作階段。若僅有一個從未修改、未命名的空白 IPT，可在 `--live` 命令加上 `--allow-blank`。測試中請保持 Inventor 閒置。

```powershell
$server = 'target/release/inventor2023-mcp.exe'
python -B tests/verify_branches80.py $server --offline
python -B tests/verify_branch_solids80.py $server --offline
python -B tests/verify_branch_solids80.py $server --live target/repair80/first
python -B tests/verify_branch_solids80.py $server --saved target/repair80/first
```

每次實測請在 `target/repair80` 下指定新的資料夾，保留檔案與紀錄供本機重讀。測試分別建立並重開兩組雙四角錐和套環，共四個 IPT，核對獨立實體、體積、面積、頂點、通孔、特徵鍵和第 7 級實體檢查。`--saved` 只比對同一執行檔與檔案雜湊並重讀紀錄，不連線 Inventor。

### CAD-42 同一外殼補面後的自交修復

先在專案根目錄用離線測試核對折返零件、星形雙錐、共面覆蓋與錯誤確認。實機驗收需要 Inventor 2023、英文公制標準零件範本和 pywin32。應從空白工作階段開始。若僅有一個未命名且從未修改的空白 IPT，可在 `--live` 命令加上 `--allow-blank`。測試期間讓 Inventor 保持閒置。

```powershell
$server = 'target/release/inventor2023-mcp.exe'
python -B tests/verify_winding81.py $server --offline
python -B tests/verify_star81.py $server --offline
python -B tests/verify_winding_solids81.py $server --offline
python -B tests/verify_winding_solids81.py $server --live target/repair81/first
python -B tests/verify_winding_solids81.py $server --saved target/repair81/first
```

每次實機驗收使用新的資料夾。四種折返形狀、雙開口星形雙錐和共面重疊件分別另存為 IPT。重開後核對實體有效性、控制資料、特徵鍵、三角網格頂點、面與邊、表面積、體積及通孔。將原始檔與紀錄留在本機。`--saved` 不啟動 Inventor，會核對執行檔與各 IPT 的雜湊及已記錄的幾何結果。
