# hv_chase：PYNQ 視覺追球

PYNQ-Z2 用 PL 裡的 HexaVision 找藍色球（HSV H105–120 / S160–255 / V25–255），
再透過 GPIO1 單線 UART（`hexapod_fw/src/pynq_link.cpp`）每 200 ms 送 `W <vx> <w>` 給 ESP32。

| 檔案 | 用途 |
|---|---|
| `hv_chase.py` | 主程式：抓影像 → PL 找球 → 決定 vx/w → 送 UART |
| `pl_driver.py` | VisionCore 驅動（DMA 送影像、讀 bbox/像素數） |
| `hexavision.bit` / `.hwh` | Overlay（axi_uartlite_0 @ 0x42C00000、vision_core_0、axi_dma_0） |

## 用法（在 PYNQ 上，root、pynq-venv）

```
python3 hv_chase.py                    # 乾跑：只印判斷，不送指令
python3 hv_chase.py --go --vx 1.0 --vx-min 0.6
python3 hv_chase.py --go --vx 1.0 --vx-min 0.6 --kick --kick-push 3.5
```

```
# 左右前腳輪流踢（要燒有 K 指令的 hexapod_fw）；aim-cx 是球在 stop-w 距離、位於左／右前腳正前方直線上時的 cx，要實測
# 對準後邊走邊修方向，走到球上緣 ymin >= --kick-ymin（或球從畫面底部消失）才停下來踢
python3 hv_chase.py --go --vx 1.0 --vx-min 0.6 --kick-mode leg --stop-w 200 --aim-cx-l 227 --aim-cx-r 413 --kick-ymin 300 --kick-approach-vx 0.8 --walk-trim 0.1
```

- ESP32 要先站好（stand），Ctrl+C 會送 STOP。
- Jupyter：開 `kick_demo.ipynb`，或在任一格 `%run hv_chase.py ... --show`，輸出區會原地更新即時畫面（每 `--show-ms` 300 ms 一張；文字改成狀態改變或每 2 秒才印一行，CSV 照舊完整）。按 ■ Interrupt 停止並送 STOP，同一格可以重跑。
- `--web`：每幀呼叫 `hv_web.start(port=--web-port)` 回傳物件的 `publish(frame, info)`，結束時 `close()`（介面見 HexaVision demo 網頁規格 v0.2 第 4 節；`hv_web.py` 是組員的網頁，不在這裡）。`info` 每幀組好，含 `uart_ms`（W/K 那次 transact 的時間）、`tel`、`lock`。`hv_web` 不存在、`start()` 失敗或 `publish()` 連錯 3 次就自動關掉，控制照跑。沒有機器人時用 `hv_info_fake.py` 產生同格式的假資料（`python3 hv_info_fake.py --print` 看內容）。
- `--show` 右邊有 ESP32 狀態面板（`T 0/1/2` 指令，每 `--tel-every` 2 個週期問一段，約 1.2 秒一輪；舊韌體回 ERR UNKNOWN 就停止詢問、顯示「-」；`--no-tel` 不問）。ESP32 過熱或電量過低鎖定（`ERR LOCK HOT/BAT`、舊韌體的中文「過熱」，或 T0 的 `lock=`）時，只送 `W 0 0`、不踢，狀態 `LOCK-HOT`；T0 回 `lock=-` 才恢復（舊韌體沒有 T，鎖了就停到結束）。
- `--kick-mode leg`：到球前（`arrived`）後原地轉到球對準下一隻腳（`aim-L`/`aim-R`）→（`--kick-ymin` > 0 時：以 `--kick-approach-vx` 前進（`walk-L`），一邊用 `--walk-trim`（直走偏移修正，+ 往右）加比例修正把球維持在那隻腳的線上，直到球上緣（最近 5 幀的中位數）`ymin >= --kick-ymin`，或球從畫面底部消失；目標 cx 從 `--aim-ymin` 時的 `--aim-cx-l/-r` 線性移到 `--kick-ymin` 時的 `--aim-near-l/-r`；超過 `--kick-approach-max` 秒還沒到，或球在遠處不見了，就不踢、回去重新對準；已經夠近（例如上一腳踢空）就直接踢，不多走）→ 送 `W 0 0` 等到 `OK IDLE`（`stop-L`）→ 送 `K L`（`KICK-L`，等 `--kick-wait` 秒，期間送 PING）→ 踢完如果看不到球，以 `--kick-back-vx` 後退 `--kick-leg-back` 秒（`BACK`，看到球就提早停），還是沒看到就直接開始 search → 下一次換另一隻腳。`--kick-ymin 0` 就是對準的地方直接踢。`--kick-w` 可以要求球更近才踢。
- 踢腿的角度、速度在 ESP32 上調：USB `kickcfg <aim> <wind> <strike> <ms>`（預設 25 20 -20 150），`kick L` / `kick R` 可以單獨測試。
- 狀態：`chase` 追、`turn` 原地轉、`arrived` 到球前停下、`lost`/`search` 找球；`--kick` 另有 `aim`/`KICK`/`BACK`。
- `--stop-w`：球的 bbox 寬度到這個值就停（預設 200）；鏡頭角度變了要重量。
- 每次執行會寫 `chase_<時間>.csv` 和 `chase_start.jpg`（已在 .gitignore）。
