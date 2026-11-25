# Volvo V40 硬體到貨後：CAN 記錄與資料整理

本文件用於取得 Volvo V40 2018 的初始 CAN 記錄，供 DBC 與車型支援開發。現有 2017 V40 DBC 和 safety fixture 尚未證實適用於 2018 車款。記錄階段只讀取 CAN，不啟用未驗證的車輛控制。

## 出發前準備

- 確認 comma four、車用線束與車輛接頭型號相符；線束不合或接線不確定時先停止，不要試插不同接頭。
- 準備筆電，安裝可用版本的 Cabana，並確認能開啟 Cabana 主畫面。
- 在 GitHub 帳號新增筆電的 SSH 公鑰；comma four 設定中啟用 SSH 並填入 GitHub username。這是讓設備取得公鑰的帳號名稱，不是密碼。
- 讓筆電與 comma four 連到同一個網路，例如同一手機熱點。記下 comma four 在該網路上的 IP。
- 建立獨立資料夾保存原始記錄與筆記，保留原始檔，不要只留截圖或已修改的 DBC。

## 首次停車記錄

選擇通風、平坦、安全的停車位置，排入 P 檔或空檔並拉妥手煞車。不要在車輛移動時操作筆電或 Cabana。先不要駛上道路，也不要啟用 openpilot 的轉向或縱向控制。

1. 安裝線束並固定 comma four；依車輛與設備說明接線。確認沒有鬆脫、夾線或妨礙踏板、方向盤與氣囊的位置。
2. 車輛先處於熄火狀態。接通設備後，觀察 comma four 是否正常開機；若有異味、異常發熱、警示燈或車輛異常，立即斷電並檢查。
3. 在車輛不移動的狀態下，切到點火通電、引擎未發動的狀態。記錄此段的實際狀態與時間。先確認 Cabana 能收到 CAN 訊息。
4. 從筆電 SSH 登入 comma four。官方文件要求先在設備設定中開 SSH 並填 GitHub username；登入帳號是 `comma`，使用筆電對應的 SSH 私鑰。
5. 在 SSH 終端啟動即時串流服務。Cabana 文件目前列出的命令為：

   ```bash
   cd /data/openpilot
   ./openpilot/system/webrtc/webrtcd.py --host 0.0.0.0 &
   ```

   設備上的程式路徑與命令可能隨安裝的軟體版本變更；若命令不存在，先記下版本與錯誤訊息，不要自行替換成來路不明的指令。

6. 在筆電啟動 Cabana，連到 comma four 的 IP：

   ```bash
   cabana --remote <comma_four_IP>
   ```

   Cabana 接收即時資料時，預設把記錄存在**執行 Cabana 的筆電** `~/cabana_live_stream/`。先確認資料有持續進來；Cabana 版本若不支援 `--remote`，先核對該版本 README 的即時串流參數。

7. 每個操作分開記錄並在筆記標上時間，避免把多種操作混成一段：
   - 點火通電、方向盤不動，記錄約 1–2 分鐘。
   - 車輛保持固定，方向盤從中間小幅向左、回中，再向右、回中；不要硬轉到止點。記錄每段開始時間與方向。
   - 只有在車主手冊允許、環境安全且確實需要補充資料時，才考慮其他引擎或車輛狀態。不要為記錄而空踩油門，也不要在不安全條件下測試踏板或 ACC。
8. 停止 Cabana 串流並確認檔案可從 Cabana 的本機記錄／回放選單開啟。備份整個 `~/cabana_live_stream/` 目錄和操作筆記。

## 這次先不要做

- 不要在公共道路上測試尚未支援的 Volvo V40 2018 控制功能。
- 不要因為沿用 2017 V40 DBC 就假設訊號位置、CAN bus、頻率或 checksum 完全一致。
- 不要用 Cabana 發送 CAN 訊息；這次只記錄和查看接收資料。
- 不要把手機熱點、SSH 連通或「Cabana 有資料」誤認為車型支援已完成。

若日後要取得車速、ACC、LKA 等行駛狀態資料，應先完成靜態記錄分析和基本車型辨識，再另行規劃安全、有人監督的資料採集；在車型與 safety 行為驗證前，不讓 openpilot 控制車輛。

## 每次記錄要附的資訊

- 車型：Volvo V40、年式 2018；可辨識的市場／配備／方向盤與大燈版本。
- 記錄日期、時間、地點環境（停車場即可，不需公開精確地址）。
- comma four 軟體版本、Cabana 版本、線束型號與接線方式。
- 車輛狀態：熄火、點火通電、引擎是否發動；方向盤、踏板、ACC 操作及各自時間。
- Cabana 顯示的 bus 編號、CAN ID、DLC、訊息週期；保留未解碼原始資料。
- 串流錯誤、掉線、設備重啟、警示燈等異常情況。

## 交付給分析時

提供未修改的 CAN 記錄目錄、上述筆記，以及 Cabana 中可疑訊號的截圖（截圖作補充，不取代原始記錄）。若資料要公開分享，先移除 VIN、GPS／路線、影像及其他可識別個人或車輛的資訊。原始檔不要直接覆寫；DBC 的每次修改另存版本並註明依據。

## 參考

- [comma 裝置 SSH 連線說明](https://docs.comma.ai/how-to/connect-to-comma/)
- [Cabana README：即時串流與本機記錄](https://github.com/commaai/openpilot/blob/master/openpilot/tools/cabana/README.md)
- [Volvo V40 2018 移植筆記與待確認 DBC 假設](volvo_v40_2018_porting_notes.md)
