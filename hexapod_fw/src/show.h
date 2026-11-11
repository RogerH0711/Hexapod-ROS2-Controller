// 表演動作：一串關鍵影格（6 隻腳的角度＋時間），用 motion 的平滑插值一格一格做完，
// 最後回到站姿並 settle。要從站姿開始；姿勢指令、過熱／低電量自動趴下都會打斷。
// 穩定性：同時抬起的腳只能是 1 隻、對角 2 隻，或三腳步態的一組（第 1/3/5 或 2/4/6 隻），
// 相鄰兩隻一起抬時重心落在支撐範圍邊上，會往那邊倒（推論）。
#pragma once
#include <Arduino.h>

namespace show {

// name：wave（打招呼）、pushup（伏地挺身）、dance（跳舞）、stretch（伸懶腰）、circle（用腿畫圓）
bool play(const String &name, String &msg);
// 伏地挺身參數（重開機恢復 -40° / 450ms / 3 下）：深度 -80..-30°，每半下 300..2000ms，1..10 下
void setPushup(float depth, int ms, int count);
bool isShow(const String &name);
void update();  // 在 loop() 裡一直呼叫
bool busy();
void cancel();

}  // namespace show
