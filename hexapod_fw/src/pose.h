// 基本姿勢：站立（到位後自動 settle）、趴下（到位後卸力）、收納／展開。
// 每個姿勢是一串步驟（目標角度＋時間），走完最後一步再做收尾（settle 或卸力）。
#pragma once
#include <Arduino.h>
#include "config.h"

namespace pose {

// 站立：lift -85° 時機身底部離地約 11cm（2026-11-05 磁磚地面實測）。
// 第 1 隻腳在 -85° 幾乎沒觸地（腳長固定不能調），改 -90° 才平均分擔重量。
// 接近垂直時改角度幾乎不改變高度，-90° 已是腳尖最低點，再往下要從機構解決。
const float STAND_LIFT[NUM_LEGS] = {-90, -85, -85, -85, -85, -85};
// 趴下：腳水平，機身底板靠在地面
const float SIT_LIFT = 0;
// 收納：機身貼地，髖全部順時針轉、抬腿往內收到小 U 快碰上板（像風車一隻疊一隻）。
// 角度 = 使用者手扳的鐵碰鐵位置往回 5°（config.h 有接觸點）；順序先轉髖再收腿（使用者指定）
const float STOW_HIP = 64;
const float STOW_LIFT[NUM_LEGS] = {103, 114, 108, 109, 114, 109};
const float STOWED_ABOVE = 60;  // 任何一隻抬腿高於這個角度就當作已收納

const uint32_t MOVE_MS = 3000;
const uint32_t STOW_HIP_MS = 2500;
const uint32_t STOW_LIFT_MS = 4000;    // 抬腿收進去要慢，越接近上板越危險
const uint32_t SETTLE_DELAY_MS = 500;  // 到位後等機構穩定再 settle

bool stand(String &msg);
bool sit(String &msg);     // 趴下後自動卸力
bool stow(String &msg);    // 趴下 → 髖轉到 STOW_HIP → 抬腿收到 STOW_LIFT → 卸力
bool unfold(String &msg);  // 上力停在收納角度 → 抬腿放到水平 → 髖轉回 0 → 站起來
bool toggleStow(String &msg);  // BOOT 鍵：看實際位置決定收納或展開
bool stowed();                 // 讀實際位置判斷是否收納中
void cancel();                 // 放棄還沒做的步驟（stop / relax / 手動 all、leg 時呼叫）
void update();
bool busy();     // 姿勢流程還沒走完（包含等 settle、卸力）
bool sitting();  // 正在趴下（或收納，最後也會卸力）

}  // namespace pose
