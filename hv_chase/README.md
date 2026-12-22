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
# 鏡頭往下傾後球貼著腳時看不到，所以對準後盲走 --kick-approach 秒再踢
python3 hv_chase.py --go --vx 1.0 --vx-min 0.6 --kick-mode leg --aim-cx-l 250 --aim-cx-r 390 --stop-w 200 --kick-approach 1.5 --kick-approach-vx 0.5
```

- ESP32 要先站好（stand），Ctrl+C 會送 STOP。
- `--kick-mode leg`：到球前（`arrived`）後原地轉到球對準下一隻腳（`aim-L`/`aim-R`）→（`--kick-approach` > 0 時：以 `--kick-approach-vx` 直走那麼多秒（`walk-L`），這段期間看不到球也不會進 lost/search）→ 送 `W 0 0` 等到 `OK IDLE`（`stop-L`）→ 送 `K L`（`KICK-L`，等 `--kick-wait` 秒，期間送 PING）→ 踢完如果看不到球，以 `--kick-back-vx` 後退 `--kick-leg-back` 秒（`BACK`，看到球就提早停），還是沒看到就直接開始 search → 下一次換另一隻腳。`--kick-approach 0`（預設）就是對準的地方直接踢。`--kick-w` 可以要求球更近才踢。
- 踢腿的角度、速度在 ESP32 上調：USB `kickcfg <aim> <wind> <strike> <ms>`（預設 25 20 -20 150），`kick L` / `kick R` 可以單獨測試。
- 狀態：`chase` 追、`turn` 原地轉、`arrived` 到球前停下、`lost`/`search` 找球；`--kick` 另有 `aim`/`KICK`/`BACK`。
- `--stop-w`：球的 bbox 寬度到這個值就停（預設 200）；鏡頭角度變了要重量。
- 每次執行會寫 `chase_<時間>.csv` 和 `chase_start.jpg`（已在 .gitignore）。
