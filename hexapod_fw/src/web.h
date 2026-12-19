// 手機網頁：ESP32 開 Wi-Fi 熱點，手機連上後開 http://192.168.4.1
// 用 Arduino 內建的同步 WebServer，請求在 loop() 裡處理，和總線控制同一個執行緒，不用加鎖。
#pragma once
#include <Arduino.h>

namespace web {

// action：執行姿勢指令（stand / sit / stow / unfold / stop / relax），回傳給網頁顯示的訊息
using ActionFn = String (*)(const String &cmd);
// walk：走路速度指令（vx 前進、vy 右移、w 右轉，各 -1..1），網頁按住按鈕時每 200ms 送一次
using WalkFn = String (*)(float vx, float vy, float w, bool fromWeb);

// joint：單獨調一個關節（leg 1..6，hip = false 是抬腿，deg 是目標角度）
using JointFn = String (*)(int leg, bool hip, float deg);

void begin(ActionFn action, WalkFn walk, JointFn joint);
void update();  // 在 loop() 裡一直呼叫

}  // namespace web
