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
// 踢球：第 1 隻（左前，side 'L'）或第 2 隻（右前，'R'）腳。從目前站姿開始（容許 8° 誤差），
// 抬腳、髖轉向正前方 → 抬腿關節快速往上甩（腳尖往外、往上掃）→ 收回 → 放下，其他 5 隻腳不動。
bool kick(char side, String &msg);
// 踢球參數（重開機恢復預設）：aim 髖往正前方轉幾度 0..40、wind 預備時抬高幾度 0..40、
// strike 甩出去時抬腿的絕對角度 -60..30、ms 甩出去花多久 80..600
void setKick(float aim, float wind, float strike, int ms);
String kickConfig();
bool isShow(const String &name);
void update();  // 在 loop() 裡一直呼叫
bool busy();
void cancel();

}  // namespace show
