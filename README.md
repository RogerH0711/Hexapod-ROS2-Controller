# 🕷️ Hexapod：12-DOF 六足機器人

![Platform](https://img.shields.io/badge/Platform-ESP32-lightgrey.svg)
![PlatformIO](https://img.shields.io/badge/Build-PlatformIO-orange.svg)
![Arduino](https://img.shields.io/badge/Framework-Arduino-teal.svg)
![Award](https://img.shields.io/badge/Award-1st_Place_in_ICTDE-gold.svg)

這個 repo 收錄兩個版本：

| 版本 | 架構 | 操作方式 |
|---|---|---|
| **v2（目前）** | 所有控制都在 ESP32 上執行，不需要電腦、Raspberry Pi 或 ROS 2 | 手機連上機器人的 Wi-Fi，用網頁上的類比搖桿遙控 |
| **v2 + PYNQ 追球** | PYNQ-Z2 用 FPGA 找球，經單線 UART 指揮 ESP32 走路 | 全自動：找球、追球、踢球 |
| **v1** | ROS 2 上位機 + ESP32，國立成功大學 114-1「數位電路導論」期末專題**第一名** | 電腦鍵盤 |

v1 的程式放在 [`legacy/`](legacy/)，說明請見下方的 [v1 章節](#v1ros-2-版本114-1-數位電路導論期末專題)。

---

## ✨ Features (v2 功能)

- **手機遙控**：ESP32 會開一個 Wi-Fi 熱點，手機連上後打開 `http://192.168.4.1`。網頁上有類比搖桿（前後 + 轉向）和兩段速度，也會即時顯示 12 顆舵機的溫度與電池電量。
- **三腳步態 (Tripod Gait)**：速度約 5 cm/s，快速檔約 5.4 cm/s。直線修正參數存在 ESP32 的 NVS，重開機後還在。
- **姿勢**：站立、趴下、收納（腳收到機身上方，方便攜帶）、展開。板子上的 BOOT 鍵按一下，就能在收納和展開之間切換。
- **PYNQ 視覺追球**：PYNQ-Z2 的 PL（HexaVision）每秒處理約 18 張影像找出藍色球，透過 ESP32 的 GPIO1 下 `W vx w` 指令，讓機器人自己轉向、追球、在球前停下，可選擇往前衝把球踢出去。詳見[下方章節](#pynq-chase)。
- **單關節調整**：USB `joint` 指令或網頁上的滑桿、±5° 按鈕，可以只動某一隻腳的某一個關節（限制在走路範圍內）。
- **表演動作**：打招呼、伏地挺身、跳舞（8 段，約 17 秒）、用腿畫圓（用逆運動學讓腳尖畫正圓）、伸懶腰（尚未實測）。
- **安全保護**
  - 溫度：60°C 警告並鎖定，65°C 自動趴下。
  - 電池：10.5V 警告，10.0V 自動趴下並鎖定。
  - 手機斷線超過 0.5 秒，自動停步。
  - 上力前先確認每個關節都在安全角度內，否則拒絕執行。
  - 站穩後自動 settle，減少舵機一直硬推造成的發熱。

---

## 🏗️ System Architecture (v2 系統架構)

```text
[ 手機瀏覽器 ] ── Wi-Fi (SoftAP) ──▶ [ ESP32 · Bus Servo Driver HAT (A) ]
  搖桿／按鈕／狀態                     ├── web     網頁與 HTTP API（/status /cmd /walk /speed）
[ PYNQ-Z2 · 攝影機 ] ── GPIO1 單線 UART ─▶ ├── pynq_link  PING / W vx w / STOP / STATS
                                       ├── gait    三腳步態產生器
                                       ├── show    表演動作（關鍵影格）
                                       ├── pose    站立／趴下／收納／展開流程
                                       ├── motion  每 40ms 插值、角度限制
                                       ├── safety  溫度與電池監控
                                       └── bus     Hiwonder 匯流排協定（115200 bps，半雙工）
                                                │
                                   2 條串接線 × 各 6 顆 HTD-45H
```

所有模組都在同一個 loop 裡輪流執行，網頁請求和匯流排通訊都在同一個執行緒裡，不需要 lock。

---

## 🛠️ Hardware (硬體)

| 零件 | 規格 | 備註 |
| :--- | :--- | :--- |
| **控制板** | Waveshare Bus Servo Driver HAT (A)，ESP32-WROOM-32E | 板上的 MP9447 會把輸入電壓降成 5V 給 ESP32 用；舵機則直接吃輸入電壓 |
| **舵機** | Hiwonder HTD-45H 匯流排舵機 × 12（45 kg·cm） | 校正值（offset）和角度限制都存在舵機裡 |
| **電源** | Hiwonder 11.1V 3S 鋰電池，2500mAh，10C | 放電用 SM-2P 接頭，鎖在 HAT 的端子台；充電另外走 DC 座。開發時用 12V 電源供應器 |
| **機構** | 自製上下鋁板（[`design/`](design/)） | 腳的尺寸：髖軸到抬腿軸 6 cm，抬腿軸到腳尖 13.5 cm |

**關節約定**

- 從上往下看，腳**順時針**編號 1～6。機器人的正前方在第 1、2 隻腳之間。
- 第 n 隻腳的抬腿是 ID `2n−1`，髖是 ID `2n`。例外：第 2 隻腳的抬腿是 ID 4、髖是 ID 3。
- 抬腿角度：0° 是水平，往上為正，-90° 大約是垂直朝下。
- 髖角度：0° 是對準機身的角，從上往下看順時針為正。

---

## 📁 Repo Layout

```text
hexapod_fw/          v2 主韌體（PlatformIO）
hexapod_servo_test/  舵機驗收／校正用的測試韌體，以及 host/bus.py（電腦端序列指令工具）
calibration/         legs.csv（各關節 offset、方向、角度限制）、servos.csv（舵機驗收紀錄）
design/              上下板 DXF、雷射切割／列印工具、髖關節間隙計算
hv_chase/            PYNQ 端的追球程式、HexaVision overlay（.bit/.hwh）與 PL 驅動
legacy/              v1 的 ROS 2 步態控制程式
```

---

## 🚀 How to Build & Run (v2)

1. 安裝 [PlatformIO](https://platformio.org/)（VS Code 擴充套件或 CLI 都可以）。
2. 設定 Wi-Fi 熱點的名稱和密碼：
   ```bash
   cp hexapod_fw/src/secrets.example.h hexapod_fw/src/secrets.h
   # 改 WIFI_SSID / WIFI_PASS（密碼至少 8 個字元；沒改的話不會開熱點）
   ```
   `secrets.h` 已經列在 `.gitignore` 裡，不會被 commit。
3. 把 HAT 上的切換開關撥到 **ESP32**，接上 `ESP32-USB` 那個 Type-C，然後燒錄：
   ```bash
   cd hexapod_fw
   pio run -t upload
   ```
4. 接上電池。手機連上熱點，打開 `http://192.168.4.1`。開機時舵機不會自己動，要按「展開」或「站立」。

**USB 序列指令**（115200 bps，輸入 `help` 可以看完整列表）

| 指令 | 說明 |
|---|---|
| `stand` / `sit` / `stow` / `unfold` | 站立／趴下／收納／展開 |
| `walk vx vy w` | 走路，三個參數範圍都是 -1～1；`walk 0 0 0` 停下 |
| `wave` / `pushup` / `dance` / `circle` / `stretch` | 表演動作 |
| `status` / `temps` | 讀 12 顆舵機的位置、溫度、電壓 |
| `joint n lift\|hip deg` | 只動第 n 隻腳的一個關節 |
| `kick L\|R` / `kickcfg [aim wind strike ms]` | 前腳踢球、調踢球參數 |
| `link on\|off` | 開關 PYNQ 指令通道（開著時 USB 看不到輸出） |
| `tlimit [警告 趴下]` | 暫時調整溫度門檻（重開機恢復 60/65） |
| `gear normal` / `gear fast` | 速度檔（= 網頁「一般／快」）：週期 1000／800 ms、擺動 40／45°、各自的直線修正整組切換；檔位存在 NVS |
| `gtrim yaw heading` | 目前這一檔的直線修正，兩檔分開存在 NVS（出廠值：一般 0.12 / -9°、快 0.15 / -9°，12/22 磁磚實測）。**換一塊 HAT 之後要重新設定** |

也可以用電腦端的工具一次送多個指令：
`python hexapod_servo_test/host/bus.py "stand" "sync" "status"`

---

## 🔧 Field Notes (v2 實戰紀錄)

1. **站著也會發熱 → settle**：站穩之後，腳尖被地面摩擦力卡住，舵機的實際位置會跟目標差一點點，於是一直出力硬推。解法是站穩後，把目標改成實際讀到的位置。
2. **第 1 隻腳沒踩到地 → 其他腳過熱**：機構誤差讓第 1 隻腳幾乎懸空，它的重量由其他腳分擔，結果別的腳的舵機在發熱。腿長不能改，所以改用軟體讓第 1 隻腳多往下壓 5°（-90°）。
3. **收納姿勢用實測撞點反推**：先用手把每隻腳扳到「鐵碰鐵」的位置，記下舵機讀數，再往回退 5° 當作收納目標。順序是先轉髖、再收腿，避免小 U 撞到上板。
4. **畫圓變成橢圓**：直接給角度時，左右擺動比上下大。量了腳的實際尺寸、改用逆運動學計算後，從腳的正前方看就是正圓。2 DOF 的腳沒辦法讓腳尖維持在同一個平面上。
5. **走不直，主要是側移而不是轉彎**：反覆實測後，用「轉向 + 移動方向」兩個參數修正，存在 NVS。
6. **控制板接上電池的瞬間燒毀**：燒掉的是降壓晶片 MP9447。檢查後發現它的輸入電壓還在規格內（12.6V，晶片可以承受到 36V）；晶片本體鼓起，量起來是斷路，周圍零件完好，研判是晶片個體不良。換上新板子之後，依序驗證了 12.2V 高電壓、有負載、熱插拔電池，都正常。這次的教訓是：先對照規格和量測結果找原因，不要急著加保護元件。
7. **目前的限制**：連續走 1 分鐘，舵機大約從 37°C 升到 55°C，髖關節最熱。推論原因是 2 DOF 的腳在支撐期會在徑向打滑，髖一直在對抗摩擦力。這是下一步要改善的地方。

---

<a id="pynq-chase"></a>

## 👁️ PYNQ 視覺追球

```text
[ USB 攝影機 ] ─▶ [ PYNQ-Z2 ]                                [ ESP32 ]
                  PS：hv_chase.py 決定 vx / w                  pynq_link → walkAction(vx, 0, w)
                  PL：HexaVision（HSV 門檻 + bbox）             500 ms 沒收到指令自動停步
                  axi_uartlite ── Pmod A Pin3 ══ 單線半雙工 ══ GPIO1（開汲極，115200）
```

**接線**：PYNQ Pmod A Pin3 接 ESP32 GPIO1，兩邊 GND 要共地。兩端都用同一條線收發（開汲極 + 上拉），每送出一行都會比對自己的回音，用來偵測碰撞。

**ESP32 指令**（每行一個指令，每個指令回一行）

| 指令 | 回覆 | 說明 |
|---|---|---|
| `PING` | `PONG` | 確認通道 |
| `W vx w` | `OK WALK` / `OK IDLE` / `ERR …` | 前進與轉向，各 -1～1；還沒站好時回 `ERR …`，過熱／電量過低鎖定時回 `ERR LOCK HOT <°C>` / `ERR LOCK BAT <V>` |
| `STOP` | `OK …` | 停步 |
| `K L` / `K R` | `OK KICK` / `ERR …` | 左前／右前腳踢球（要停著、站好） |
| `BUSY` | `OK BUSY` / `OK IDLE` | 踢球或表演是否還在做 |
| `T 0` | `T0 eng=1 mode=IDLE lock=- bat=11.08 pct=29 max=40 warn=60 sit=65` | 整體狀態（給 PYNQ 畫面） |
| `T 1` / `T 2` | `T1 1:-90.0:40 2:-0.2:35 …` | 第 1–3／4–6 隻腳每顆馬達 `ID:角度:溫度`，沒讀到是 `-` |
| `STATS` | 計數 | 收到的行數、走路指令數、錯誤數 |

GPIO1 同時也是 USB 序列埠的 TX，所以通道開著時 USB 看不到輸出（但還收得到指令）；用 USB 輸入 `link off` 恢復。

**執行**（在 PYNQ 上；機器人先 `stand`）

```bash
cd hv_chase
python3 hv_chase.py                                   # 乾跑：只印判斷，不送指令
python3 hv_chase.py --go --vx 1.0 --vx-min 0.6         # 追球
python3 hv_chase.py --go --vx 1.0 --vx-min 0.6 --kick  # 追球 + 整台衝過去推球
python3 hv_chase.py --go --vx 1.0 --vx-min 0.6 --kick-mode leg --aim-cx-l 250 --aim-cx-r 390  # 左右前腳輪流踢
```

狀態機：`search`（原地轉著找）→ `turn`（球偏太多先原地轉）→ `chase`（邊走邊修正方向，越近越慢）→ `arrived`（bbox 寬度達 `--stop-w` 停下，有遲滯避免抖動）→ `aim` → `KICK`（衝到球消失在鏡頭下後再推一段）→ `BACK`（球沒看到才後退）。參數說明見 [`hv_chase/README.md`](hv_chase/README.md)。

**調校紀錄**

1. **原地踏步**：髖的擺幅是 40° × vx，vx 低於約 0.3 時幾乎不動，所以設了 `--vx-min` 下限。
2. **追／停來回切換**：球的寬度在門檻附近抖動，加了遲滯（`--stop-hyst`）和畫面底緣的遲滯。
3. **踢不到球就後退**：改成「衝到球從畫面消失，再多推 `--kick-push` 秒」，而且球還看得到就不後退。
4. **馬達過熱**：連續踢球約 1 分鐘會到 60°C 鎖定，需要休息降溫。

**待測**：鏡頭目前往下傾斜，看得到腳邊，但能看多遠還沒測；地毯不平，保麗龍球容易亂滾。

---

<a id="v1ros-2-版本114-1-數位電路導論期末專題"></a>

## 🏆 v1：ROS 2 版本（114-1「數位電路導論」期末專題）

> 本專案為國立成功大學114-1「數位電路導論」課程期末專題第一名作品。
> 透過整合 ROS 2 框架與 ESP32 微控制器，實現 12 自由度（12-DOF）六足機器人的低延遲步態控制與即時運動學解算，展現軟硬體協同設計 (Hardware-Software Co-design) 之系統架構能力。

### 🎥 System Demonstration (動態展示)
點擊 GIF 即可跳轉至 YouTube 觀看完整展示影片：
[![Hexapod Demo](https://github.com/user-attachments/assets/bb4db6a3-ee62-4f9b-b1e7-5472a5d9b68e)](https://youtu.be/VLPHDPNgL0g)

### 🏗️ System Architecture (系統架構與全機視角)

本專案採用**軟硬體解耦**的設計思維，將上層的演算法邏輯與底層的硬體驅動分離，以確保系統的高擴充性與穩定度。

<p align="center">
  <img src="https://github.com/user-attachments/assets/396aaf5b-394f-4dcf-a906-0b74dd5aedd9" alt="Full Robot View" width="500">
</p>

```text
[ Upper Level: ROS 2 / PC ]
 ├── 🧠 Gait Controller (run_publisher_final.py)
 │    ├── Multi-threading Keyboard Listener (異步指令接收)
 │    └── Tripod Gait Generator (三角步態軌跡計算)
 │
 └── 📡 Bus Servo Driver Node (依賴庫整合)
      └── Translates JointTrajectory to Serial Packets

[ Lower Level: Hardware / ESP32 ]
 ├── 🔌 ESP32 Microcontroller (Firmware: Serial Parsing & PWM)
 └── ⚙️ 12 x Hiwonder Serial Bus Servos
```

### 🛠️ Hardware Specifications (硬體與零件選型)

為了達成高精度的步態控制與穩定的系統供電，本專案在硬體選型與佈線上經過嚴格評估，實現動力電源與邏輯電源的穩定分配。

| Component (零件名稱) | Specification / Model (規格型號) | Purpose in System (系統用途) |
| :--- | :--- | :--- |
| **Microcontroller** | Bus Servo Driver HAT (A) with **ESP32-WROOM-32E** | 擔任底層核心硬體，負責解析 ROS 2 傳來的串列封包，並生成對應的控制訊號。利用其雙核心與高時脈優勢處理即時控制。 |
| **Actuators** | **Hiwonder** Serial Bus Servos (45kg.cm High Torque) x 12 | 提供 12 自由度的關節動力。採用串列匯流排馬達而非傳統 PWM 馬達，大幅減少配線複雜度，並支援角度回讀功能。 |
| **Power Supply** | 12V / 10A AC/DC Adapter| 為 12 顆高扭力伺服馬達提供瞬間大電流，確保多軸連動時不會因壓降而導致控制器重啟。 |
| **Structure** | Custom Hexapod Frame | 六足機器人實體機構支撐，確保多軸連動時的結構剛性與幾何對稱性。 |
<p align="center">
  <img src="https://github.com/user-attachments/assets/a7653139-2633-4227-a940-65b92d0868f8" alt="Hardware Board" width="45%">
  <img src="https://github.com/user-attachments/assets/8e1fcf93-48db-4223-8cf7-252d6949433c" alt="Serial Bus Servos" width="45%">
</p>

### 💻 Gait Controller (步態控制核心)

上位機的運算核心為 `legacy/run_publisher_final.py`，負責六足機器人的步態生成與指令發布。主要設計包含：

1.  **非同步多執行緒設計 (Multi-threading with Locks)**
    導入 `threading.Thread` 與 `threading.Lock()`，將「鍵盤指令監聽」與「步態運動主循環」分離。確保在進行三角步態（Tripod Gait）計算與發布時，系統仍能零延遲地響應使用者的中斷或轉向指令。
2.  **ROS 2 Trajectory Publishing**
    將計算出的各關節角度，封裝成標準的 `JointTrajectory` 訊息格式，發布週期為 250ms。這個數值是實測夾出來的：**週期過短時系統會當機，過長則步態速度不足**，250ms 是兩個邊界之間能穩定運行的值。

    當機的原因推測為上位機的發布速率超過下游序列鏈路（driver node → 序列埠 → ESP32 → 12 顆匯流排馬達）的處理能力，未被消化的指令在佇列中持續累積所致。**當時並未進一步驗證瓶頸是落在序列埠頻寬，或是每顆馬達逐一寫入的往返延遲**——兩者對應的解法並不相同。以此專案的規模回頭看，較正確的做法應是在 ROS 2 的 QoS 層級設定有界佇列與適當的可靠性策略（步態指令屬於「僅最新值有意義」的資料），而非以人工試出一個發布週期來迴避問題。
3.  **三角步態實作 (Tripod Gait)**
    將 6 條腿分為兩組（Tripod 1 & Tripod 2），透過狀態機邏輯實現前進、後退與原地轉向，並保留 `LIFT_OFFSET` 與 `PAN_OFFSET` 的參數化設計，方便後續調整。

### 🔧 My Contribution & Field Notes (個人貢獻與實戰紀錄)

我在本專案擔任 **專案組長與系統整合 (Project Lead & System Integrator)**，負責統籌六人團隊的分工與進度、建置主機端的 ROS 2 環境與 workspace 編譯、參與機構組裝，並執行從「程式跑得起來」到「機器人真的會走」之間的全機整合與除錯。

比起功能清單，這個專案真正教會我的東西寫在下面。開發期間我們累計損毀 **3 顆伺服馬達與 2 片控制板**，以下是各次失效的原因判定與後續處置：

#### 1. 未設定角度上下限 → 堵轉燒毀

初期未在馬達端設定關節的角度限制，步態指令將關節推向超出機構容許的位置。馬達抵住機構極限後無法到位，持續以最大扭力堵轉 (stall)，電流迅速攀升並冒煙。

**處置：** 在馬達設定與上位機指令兩端同時加上角度限制。**軟體端的限制不能取代硬體端的限制**——只要有任何一個指令來源繞過軟體檢查，馬達仍會撞到底。

#### 2. 指令發布頻率過高 → 熱累積燒毀

上位機以過高的頻率發布關節指令，馬達持續高頻作動，產生的熱量超過散熱速率而燒毀。

**這次失效最值得記錄的一點是：我們事前已經啟用了原廠軟體的溫度保護功能，但它沒有攔下這次損壞。** 保護機制的觸發速度跟不上實際的熱累積速率，因此無法作為唯一的防線。此後我們改以控制發布週期從源頭限制作動頻率，而非依賴事後的保護機制。

#### 3. 出廠不良品 → 持續發熱燒毀

一顆馬達自始就完全無法作動，但仍持續接收指令並發熱，最終燒毀。排查後確認為出廠即存在的瑕疵，與控制端無關。

**這次的教訓是排查順序：** 症狀（馬達不動）與軟體 bug 的表現一模一樣，我們一開始往程式的方向找。**面對「不會動」的關節，應先以單顆馬達的獨立測試排除硬體不良，再回頭檢查控制邏輯**，否則會在錯誤的方向上耗掉大量時間，而故障品在這段期間仍在持續受熱。

#### 4. 螺絲掉落造成短路 → 控制板燒毀

組裝過程中一顆螺絲掉落至通電的控制板上，跨接電路造成短路，板子當場冒煙報廢。

**處置：** 之後只要在板子上方進行任何作業，一律先鋪一層塑膠保護膜，讓掉落的金屬件落在膜上而非電路上。同時自備電動螺絲起子以減少手動作業時的失手機率。**採用此措施後，未再因相同原因損失任何一片控制板。**

### 🔗 Hardware & Dependencies (硬體與底層驅動依賴)

本專案的成功運作，建立在以下優秀的開源驅動與工具庫之上。感謝以下 Repository 提供底層的通訊與校正支援：

  * **[zlink-bus-servo-driver](https://github.com/alianlbj23/zlink-bus-servo-driver.git)**
    作為 ROS 2 與匯流排馬達之間的通訊橋樑，負責處理底層的封包轉換與序列埠發送。
  * **[ESP32\_servo\_control](https://github.com/Steven0811/ESP32_servo_control.git)**
    燒錄於 ESP32 的韌體核心，負責接收上位機指令並輸出高精度的 PWM 訊號至 12 顆伺服馬達。
  * **[tools](https://github.com/screamlab/tools.git)**
    用於機器人組裝初期的零點校正與環境變數建置。

### 🚀 How to Run (執行方式)

#### 1. Environment Setup

請確保已安裝 ROS 2 (Humble/Foxy) 並編譯上述依賴庫的工作區 (Workspace)。

#### 2. Launching the Controller

```bash
# 啟動底層通訊節點 (依賴庫)
ros2 launch zlink_bus_servo_driver bus_servo_driver.launch.py

# 啟動本專案之步態控制大腦
python3 legacy/run_publisher_final.py
```

#### 3. Controls

  * `W` : 前進 (Walk Forward)
  * `S` : 後退 (Walk Backward)
  * `A` : 原地左轉 (Turn Left)
  * `D` : 原地右轉 (Turn Right)
  * `[Space]` : 停止並回到站立姿態 (Stand)
  * `Q` : 安全退出程式 (Quit)

### 👥 Contributors & Acknowledgements (團隊貢獻與致謝)

本專案為 6 人團隊協作成果，感謝所有成員的專業分工與投入，讓這個六足機器人得以從理論走向實體。以下為團隊成員與職責劃分：

* **[謝〇祐]** ([@RogerH0711](https://github.com/RogerH0711)) - **Project Lead & System Integrator (專案組長與系統整合)**
  * 統籌六人團隊分工、開發進度與系統架構規劃。
  * 建置主機端 ROS 2 開發環境與 workspace 編譯，參與機構組裝。
  * 負責上位機操作與全機軟硬體之最終系統整合、失效分析與防護措施導入。
* **[蔡〇森]** ([@Andy5533](https://github.com/Andy5533)) , **[廖〇嘉]** ([@PatrickLoveCode](https://github.com/PatrickLoveCode)) - **Algorithm & Software Engineers (演算法與軟體開發)**
  * 規劃底層程式碼架構。
  * 負責步態控制程式 (`run_publisher_final.py`) 的規格制定與實作，包含馬達配置與關節相對位置的定義、非同步多執行緒與中斷控制邏輯，以及後續除錯。
* **[陳〇融]**, **[顏〇勳]** - **Hardware & Mechanical Engineers (硬體與機構工程)**
  * 負責六足機器人實體機構組裝與伺服馬達走線設計。
  * 規劃 ESP32 控制板電源分配與硬體線路連接。
* **[黃〇銓]** - **QA & Field Testing (測試與調校)**
  * 執行伺服馬達零點硬體校正。
  * 負責步態參數調優與實際場域運行之壓力測試。
