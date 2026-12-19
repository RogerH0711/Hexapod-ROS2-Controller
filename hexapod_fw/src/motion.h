// 姿勢插值：給 6 隻腳的目標角度和時間，每 TICK_MS 送一次中間點給 12 顆舵機（cosine 緩起緩停）。
// 卸力後第一次動作會先讀實際位置當起點；有關節離角度限制太遠就拒絕，避免一開始就甩過去。
#pragma once
#include <Arduino.h>
#include "config.h"

struct LegAngles {
  float lift;  // 度，見 config.h 的角度約定
  float hip;
};

namespace motion {

const uint32_t TICK_MS = 40;  // 12 顆 move 封包約 10ms，留時間給其他讀取

// 開始移動到 target；成功回 true。msg 會寫入拒絕原因或「被限制擋住」的提醒。
// ease = false 時等速移動（畫圓這種密集關鍵影格用，不然每格頭尾都減速會一頓一頓）
bool start(const LegAngles target[NUM_LEGS], uint32_t ms, String &msg, bool ease = true);
void update();  // 在 loop() 裡一直呼叫
bool busy();
// 步態用：每 TICK_MS 直接送一組目標（不插值），照走路範圍 walkMin..walkMax 夾住。
// 要上力而且沒有插值動作在跑才會送，否則回 false。
bool stream(const LegAngles target[NUM_LEGS]);
void stop();   // 停在目前的中間點（仍上力）
// 把目標改成實際位置。站著時腳尖被摩擦力卡住、推不到目標，舵機會一直出力發熱（2026-11-05 實測）
bool settle(String &msg);
void relax();  // 12 顆全部卸力
// 單獨調一個關節（j：0..5 = 第 1..6 隻腳的抬腿、6..11 = 髖），其他 11 顆維持原位。
// 角度夾在走路範圍內（髖 ±43° 不會撞到隔壁腳）；卸力中呼叫會讓 12 顆在目前位置上力。
bool moveJoint(int j, float deg, String &msg);
const JointCfg &joint(int j);  // 關節順序同上
String jointLabel(int j);      // 「第 1 隻腳的髖（ID 2）」
float posToDeg(const JointCfg &c, float pos);
// 讀實際位置和目標比對，差超過 maxErr 單位的印出來（可能被東西擋住），回傳有幾顆
int reportLag(int maxErr);
bool engaged();  // 是否上力中（有在控制）
void target(LegAngles out[NUM_LEGS]);  // 目前的目標角度（未上力時無意義）

}  // namespace motion
