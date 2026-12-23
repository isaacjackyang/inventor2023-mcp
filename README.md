# Inventor 2023 MCP

在 Windows 上透過 MCP 的標準輸入輸出（stdio）操作 Autodesk Inventor 2023。伺服器以 Rust 實作，透過本機 COM 連接 Inventor。此版本為 `0.10.2-dev.68`，提供 [377 個工具與輸入規格](tools.json)。

| 工作 | 功能 |
| --- | --- |
| 零件 IPT | 草圖、拘束、參數與特徵建模、鈑金、幾何檢查 |
| 組合件 IAM | 放置元件、組合拘束、運動與干涉檢查 |
| 工程圖 | 建立視圖、自動標註尺寸、設定孔軸配合與幾何公差、排列標註。詳見[工程圖指南](DRAWING.md) |
| 輸出 | 依文件類型輸出原生檔、STEP、STL、PDF、DWG、DXF 或 PNG |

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
