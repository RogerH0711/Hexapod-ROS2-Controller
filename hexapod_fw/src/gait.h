// 三腳步態：第 1/3/5 隻腳一組、第 2/4/6 隻一組，輪流抬起前擺、著地後推。
// 每隻腳只有抬腿＋髖 2 DOF，腳尖只能沿髖軸的圓弧動（切線方向）。所以每隻腳的髖擺動量
// 依它在機身上的方位按比例分配：要讓機身往方向 v 走，支撐腳的髖要轉 ∝ (−v)·切線。
// 推不到的徑向分量會打滑（6 隻腳平均分佈，所以各方向打滑程度一樣）。
// 原地轉向時所有腳都走切線方向，幾乎不打滑。參考舊版 run_publisher_final.py（抬腳 30°、擺動 ±20°）。
#pragma once
#include <Arduino.h>

namespace gait {

// 機身座標：x = 前方（第 1、2 隻腳中間），y = 右方；腳的方位角從前方順時針量
const float LEG_AZIMUTH[6] = {-30, 30, 90, 150, 210, 270};

const float STROKE = 40;   // 支撐期髖最大總擺動量（度），= ±20°（同舊版）；±15° 時同樣 8 週期只走 28cm、±20° 走 36–49cm
const float TURN = 30;     // 原地轉向時的總擺動量（度）
const float LIFT = 30;     // 擺動期抬腿多少（度），從站姿往上
const float PERIOD_MS = 1000;  // 預設週期（兩組各擺動一次）。實測 1.2→1.0s 步長不變、快 25%；
                               // 1.0 以下步長開始變短（0.8s：步長 4.3cm、5.4cm/s，使用者看過可以）
const float FAST_PERIOD_MS = 800;  // 網頁「快」檔
// 速度檔：每一檔一整組（週期、支撐期擺動、直線修正）。網頁「一般／快」、USB `gear` 切換，
// 走路中也可以切。目前的檔位和每一檔的直線修正存 NVS（重開機保留）。
// 直線修正的出廠值 = 2026-12-22 晚上磁磚上實測走直的值。
const int GEAR_NORMAL = 0, GEAR_FAST = 1;
const float GEAR_PERIOD_MS[2] = {PERIOD_MS, FAST_PERIOD_MS};
const float GEAR_STROKE[2] = {40, 45};
const float GEAR_TRIM_DEFAULT[2] = {0.12f, 0.15f};
const float GEAR_HEADING_DEFAULT[2] = {-9, -9};
void setGear(int g);          // 套用那一檔的週期、擺動、直線修正，並記住檔位
int gear();
const char *gearName(int g);  // "一般" / "快"
void setPeriod(float ms);     // 暫時改週期（觀察／調參用，重開機恢復；換檔會蓋掉）
float period();
void setStroke(float deg);   // 暫時改支撐期總擺動量（10..50 度，重開機或換檔恢復該檔的值）
float stroke();
void begin();                 // 開機時呼叫：從 NVS 讀回直線修正
// 直線修正，目前這一檔的，存在 NVS（重開機保留，兩檔分開）：
//   yaw     前進時疊加 yaw × vx 的轉向（負 = 往左修），範圍 ±0.5
//   heading 平移方向轉幾度（負 = 往左修），範圍 ±45°，修正側滑
void setTrim(float yaw, float heading);
float trim();
float heading();
const float HIP_LIMIT = 40;    // 走路時髖不超過 ±40°（隔壁腳停 0° 時 ±55° 會撞）
const uint32_t WATCHDOG_MS = 500;  // 網頁搖桿多久沒更新就自動停

// 速度指令，各 -1..1：vx 前進、vy 右移、w 右轉（從上往下看順時針）。
// fromWeb = true 時啟用 watchdog（手機斷線會停），USB 測試時不用。
bool command(float vx, float vy, float w, bool fromWeb, String &msg);
void halt();      // 立刻停在原地（stop 按鈕、被姿勢指令打斷）
void update();    // 在 loop() 裡一直呼叫
bool walking();   // 步態進行中（包含收步回到中間）
void print();     // 印出目前狀態

}  // namespace gait
