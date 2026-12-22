// PYNQ 指令通道：GPIO1（= HAT Pin10 = PYNQ Pmod A Pin3）單線半雙工 UART1，115200。
// 規則同 esp32_halfduplex_echo：PYNQ 是主控，送一行（'\n' 結尾）後等回覆；ESP32 只回一行，
// 不主動說話。兩邊都會聽到自己送出的位元組，要自己濾掉。
// 指令：
//   PING              → PONG
//   W <vx> <w>        → walkAction(vx, 0, w, fromWeb = true)，500 ms 沒更新會自動收步
//                       回覆 OK WALK / OK IDLE / ERR <原因>
//   STOP              → 等同 W 0 0（收步停下）
//   K <L|R>           → 左前／右前腳踢球（要停著、站好），回覆 OK KICK / ERR <原因>；
//                       踢的期間（約 1.3 秒）W 會回 ERR 表演中，可以用 PING 保持通訊
//   BUSY              → OK BUSY（踢球或表演中）/ OK IDLE
//   T <0|1|2>         → 狀態（給 PYNQ 畫面）：T0 整體（上力、模式、鎖定、電池、最高溫、門檻），
//                       T1／T2 第 1–3／4–6 隻腳每顆馬達的 ID:角度:溫度（只讀背景監控存好的值）
//   STATS             → 計數器
// 過熱／電量過低鎖定時，被擋下的 W、K 回 ERR LOCK HOT <最高溫> / ERR LOCK BAT <電壓>
// 注意：GPIO1 原本是 USB 序列埠的 TX（UART0），通道開著時 USB 看不到韌體印的字，
// 只看得到通道上的往來（CH343 RX 也接在這條線上）；USB 打字輸入照常可用。
// USB 打 `link off` 把 GPIO1 還給 USB 輸出，`link on` 再接回 PYNQ。
#pragma once
#include <Arduino.h>

namespace pynq {

using WalkFn = String (*)(float vx, float vy, float w, bool fromWeb);
using KickFn = bool (*)(char side, String &msg);  // 成功回 true；失敗 msg 是原因
using BusyFn = bool (*)();

void begin(WalkFn walk, KickFn kick, BusyFn busy);  // 開機時預設開啟
void update();            // 在 loop() 裡一直呼叫
void setEnabled(bool on);
bool enabled();
void print();             // 印出計數器（link off 時才看得到）

}  // namespace pynq
