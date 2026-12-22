#include "show.h"
#include "config.h"
#include "gait.h"
#include "motion.h"
#include "pose.h"
#include "safety.h"

namespace show {
namespace {

struct Frame {
  LegAngles legs[NUM_LEGS];
  uint16_t ms;
  bool linear;  // 等速（密集關鍵影格用）；否則緩起緩停
};

const int MAX_FRAMES = 96;  // 跳舞 77 格最多；超過的格子 frame() 會直接丟掉
const uint32_t SETTLE_DELAY_MS = 500;

Frame g_frames[MAX_FRAMES];
int g_n = 0, g_cur = 0;
bool g_active = false;
uint32_t g_settleAt = 0;
LegAngles g_pose[NUM_LEGS];  // 編排時的「目前姿勢」，每加一格就更新

void reset() {
  g_n = 0;
  for (int i = 0; i < NUM_LEGS; i++) g_pose[i] = {pose::STAND_LIFT[i], 0};
}

void frame(uint16_t ms, bool linear = false) {
  if (g_n >= MAX_FRAMES) return;
  memcpy(g_frames[g_n].legs, g_pose, sizeof(g_pose));
  g_frames[g_n].linear = linear;
  g_frames[g_n++].ms = ms;
}

void standAll() {
  for (int i = 0; i < NUM_LEGS; i++) g_pose[i] = {pose::STAND_LIFT[i], 0};
}

// 腳 n（1..6）的抬腿：相對站姿往上幾度
void lift(int n, float up) { g_pose[n - 1].lift = pose::STAND_LIFT[n - 1] + up; }
void hip(int n, float deg) { g_pose[n - 1].hip = deg; }

// 打招呼：第 2 隻腳（右前）抬高、髖左右揮 3 次。只抬 1 隻，另外 5 隻撐著。
void buildWave() {
  lift(2, 125);  // -85 → +40
  frame(800);
  for (int k = 0; k < 3; k++) {
    hip(2, 20);
    frame(350);
    hip(2, -20);
    frame(350);
  }
  hip(2, 0);
  frame(300);
  standAll();
  frame(800);
}

// 伏地挺身：6 隻腳一起在站姿和 depth 之間來回。腳離垂直越遠越吃力，所以每下都短。
// 腳尖會往外滑，磁磚上有點卡卡（2 DOF 的限制），快一點（450ms）比較順。
// 預設值給網頁用，USB 可以用 pushup <深度> <ms> <次數> 實驗。
float g_pushDepth = -40;  // -50° 沉約 3cm、-40° 沉約 5cm（使用者選 -40）；連做兩次 ID 11 會 +9°C，靠 60°C 鎖定擋住
uint16_t g_pushMs = 450;  // 700ms 卡卡的；450ms 比較順；350ms 時第 4、6 隻腳升到 47–53°C
int g_pushCount = 3;

void buildPushup() {
  for (int k = 0; k < g_pushCount; k++) {
    for (int i = 0; i < NUM_LEGS; i++) g_pose[i].lift = g_pushDepth;
    frame(g_pushMs);
    standAll();
    frame(g_pushMs);
  }
}

void allLift(float deg) {  // 絕對角度
  for (int i = 0; i < NUM_LEGS; i++) g_pose[i].lift = deg;
}
void allHip(float deg) {  // 6 隻髖一起轉 = 機身原地扭，相鄰腳距離不變
  for (int i = 0; i < NUM_LEGS; i++) g_pose[i].hip = deg;
}
void tripod(int g, float up) {  // g = 0：第 1/3/5 隻；1：第 2/4/6 隻
  for (int n = 1 + g; n <= NUM_LEGS; n += 2) lift(n, up);
}
void standLifts() {
  for (int i = 0; i < NUM_LEGS; i++) g_pose[i].lift = pose::STAND_LIFT[i];
}

// 腳尖在「從腳正前方看過去」的平面上走到 (y 左右, z 上下)（cm，z 從抬腿軸量起），反推兩個關節角：
//   z = L·sinθ → θ = asin(z/L)；腳尖到髖軸的水平距離 ρ = d + L·cosθ；y = ρ·sinψ → ψ = asin(y/ρ)
// 2 DOF 沒辦法讓腳尖留在同一個平面，前後（徑向）會跟著晃，所以只有從腳正前方看是正圓。
LegAngles legAt(float y, float z) {
  float th = asinf(constrain(z / LEG_LENGTH_CM, -1.0f, 1.0f));
  float rho = LEG_HIP_TO_LIFT_CM + LEG_LENGTH_CM * cosf(th);
  float psi = asinf(constrain(y / rho, -1.0f, 1.0f));
  return {(float)(th * RAD_TO_DEG), (float)(psi * RAD_TO_DEG)};
}

// legs 這幾隻腳的腳尖一起畫半徑 7.5cm 的圓（圓心在抬腿軸上方 5.5cm → 抬腿約 -8..74°、髖 ±24°），
// 每圈 16 點、等速，順時針 turns 圈再逆時針 turns 圈，最後髖回正（腳還抬著）。
// 第一版直接給角度（抬腿 ±35°、髖 ±35°）時左右 19.5cm、上下 12.7cm，使用者看到是扁的 → 改用上面的反推。
// 同時抬的腳要符合穩定性原則（1 隻或對角 2 隻）。
void circles(std::initializer_list<int> legs, int turns, uint16_t stepMs = 80) {
  const int N = 16;
  const float R = 7.5, Z0 = 5.5;
  for (int n : legs) g_pose[n - 1] = legAt(0, Z0 + R);  // 從圓的最上方開始
  frame(stepMs * 8);
  for (int dir : {1, -1})
    for (int k = 1; k <= turns * N; k++) {
      float a = dir * TWO_PI * k / N;
      for (int n : legs) g_pose[n - 1] = legAt(R * sinf(a), Z0 + R * cosf(a));
      frame(stepMs, true);
    }
  for (int n : legs) g_pose[n - 1].hip = 0;
  frame(stepMs * 4);
}

// 跳舞：8 段約 17 秒，所有動作都對齊 1 拍 = BEAT（第一版只有踏步＋扭 4 小節；使用者陸續要求
// 動作大一點、複雜一點、加入畫圓、拿掉結尾揮手、節奏調好一點）。
// 離地的腳任何時候都只有 1 隻、對角 2 隻或三腳一組；傾身那側的腳比較吃力，所以只停 2 拍。
void buildDance() {
  const uint16_t BEAT = 250;
  // 1. 上下點頭 2 次（各 1 拍下、1 拍上）
  for (int k = 0; k < 2; k++) {
    allLift(-65);
    frame(BEAT);
    standLifts();
    frame(BEAT);
  }
  // 2. 三腳輪流踏步（抬 40°）各 2 次
  for (int k = 0; k < 2; k++)
    for (int g = 0; g < 2; g++) {
      tripod(g, 40);
      frame(BEAT);
      standLifts();
      frame(BEAT);
    }
  // 3. 左右傾身：左側（第 5、6、1 隻）彎下去機身往左傾，再換右側（第 2、3、4 隻），各 2 拍
  for (int side = 0; side < 2; side++) {
    const int legs[2][3] = {{5, 6, 1}, {2, 3, 4}};
    for (int n : legs[side]) g_pose[n - 1].lift = -60;
    frame(2 * BEAT);
    standLifts();
    frame(2 * BEAT);
  }
  // 4. 波浪：第 1 → 6 隻依序抬起再放下，每次只有一隻離地（前一隻完全放下才抬下一隻）
  for (int n = 1; n <= NUM_LEGS; n++) {
    lift(n, 40);
    frame(BEAT);
    standLifts();
    frame(BEAT);
  }
  // 5. 邊踏邊扭：一組抬起的同時機身往一邊扭，換另一組時往另一邊扭，2 次
  for (int k = 0; k < 2; k++)
    for (int g = 0; g < 2; g++) {
      tripod(g, 40);
      allHip(g ? -25 : 25);
      frame(BEAT);
      standLifts();
      frame(BEAT);
    }
  // 6. 大扭動：+25 → -25 → 回正
  allHip(25);
  frame(2 * BEAT);
  allHip(-25);
  frame(2 * BEAT);
  allHip(0);
  frame(2 * BEAT);
  // 7. 雙腿畫圓：對角的第 2、5 隻腳一起畫，順時針一圈再逆時針一圈（每圈 5 拍）
  circles({2, 5}, 1, BEAT * 5 / 16);
  standAll();
  frame(2 * BEAT);
  // 8. 鞠躬：前面的第 1、2 隻腳彎到 -35°（前端約低 5.7cm）、兩側第 3、6 隻彎一半，機身整個往前傾，
  //    所有腳都還著地。停 3 拍再起來。（-55° 只低約 2.4cm，使用者說不夠明顯）
  g_pose[0].lift = g_pose[1].lift = -35;
  g_pose[2].lift = g_pose[5].lift = -65;
  frame(2 * BEAT);
  frame(3 * BEAT);
  standAll();
  frame(2 * BEAT);
}

// 伸懶腰：對角兩隻一組（1+4、2+5、3+6）抬起往外伸、停一下再放下，像波浪
void buildStretch() {
  for (int n = 1; n <= 3; n++) {
    lift(n, 115);  // 約 +30°
    lift(n + 3, 115);
    frame(700);
    frame(500);  // 停住
    standAll();
    frame(600);
  }
}

// 畫圓：第 2 隻腳（右前）順時針 2 圈再逆時針 2 圈。只抬 1 隻，另外 5 隻撐著。
void buildCircle() {
  circles({2}, 2);
  standAll();
  frame(700);
}

// 踢球參數：左前腳（第 1 隻）髖 + = 往正前方，右前腳（第 2 隻）髖 - = 往正前方（從上往下看順時針為 +）
float g_kickAim = 25, g_kickWind = 20, g_kickStrike = -20;
uint16_t g_kickMs = 150;

void buildKick(int n) {
  const float s = n == 1 ? 1 : -1;
  lift(n, g_kickWind);  // 預備：腳尖稍微離地，腳轉向正前方
  hip(n, s * g_kickAim);
  frame(300);
  g_pose[n - 1].lift = g_kickStrike;  // 甩出去：抬腿關節往上，腳尖往外、往上掃過球
  frame(g_kickMs, true);
  frame(120);  // 停一下讓腳跟球接觸完
  lift(n, g_kickWind);
  frame(300);
  lift(n, 0);  // 放回站姿高度，髖回正
  hip(n, 0);
  frame(400);
}

bool startFrame(String &msg) {
  const Frame &f = g_frames[g_cur];
  return motion::start(f.legs, f.ms, msg, !f.linear);
}

}  // namespace

void setPushup(float depth, int ms, int count) {
  g_pushDepth = constrain(depth, -80.0f, -30.0f);
  g_pushMs = constrain(ms, 300, 2000);
  g_pushCount = constrain(count, 1, 10);
}

void setKick(float aim, float wind, float strike, int ms) {
  g_kickAim = constrain(aim, 0.0f, 40.0f);
  g_kickWind = constrain(wind, 0.0f, 40.0f);
  g_kickStrike = constrain(strike, -60.0f, 30.0f);
  g_kickMs = constrain(ms, 80, 600);
}

String kickConfig() {
  return String("踢球參數：aim ") + g_kickAim + "°  wind " + g_kickWind + "°  strike " + g_kickStrike + "°  " +
         g_kickMs + " ms";
}

bool kick(char side, String &msg) {
  int n = side == 'L' || side == 'l' ? 1 : side == 'R' || side == 'r' ? 2 : 0;
  if (!n) {
    msg = "要指定 L（左前）或 R（右前）";
    return false;
  }
  if (safety::locked()) {
    msg = safety::lockMessage();
    return false;
  }
  if (gait::walking()) {
    msg = "走路中，先停下來";
    return false;
  }
  if (g_active || !motion::engaged() || motion::busy() || pose::busy()) {
    msg = "要先站好（stand）才能踢";
    return false;
  }
  LegAngles t[NUM_LEGS];
  motion::target(t);
  for (int i = 0; i < NUM_LEGS; i++) {
    // 走完路 settle 之後會差幾度，放寬到 8°；其他腳就停在原地
    if (fabsf(t[i].lift - pose::STAND_LIFT[i]) > 8 || fabsf(t[i].hip) > 8) {
      msg = "要先站好（stand）才能踢";
      return false;
    }
  }
  g_n = 0;
  memcpy(g_pose, t, sizeof(g_pose));
  buildKick(n);
  g_cur = 0;
  g_settleAt = 0;
  g_active = startFrame(msg);
  if (g_active) msg = n == 1 ? "左前腳踢球" : "右前腳踢球";
  return g_active;
}

bool isShow(const String &name) {
  return name == "wave" || name == "pushup" || name == "dance" || name == "stretch" || name == "circle";
}

bool play(const String &name, String &msg) {
  if (safety::locked()) {
    msg = safety::lockMessage();
    return false;
  }
  if (gait::walking()) {
    msg = "走路中，先停下來";
    return false;
  }
  if (g_active || !motion::engaged() || motion::busy() || pose::busy()) {
    msg = "要先站好（stand）才能表演";
    return false;
  }
  LegAngles t[NUM_LEGS];
  motion::target(t);
  for (int i = 0; i < NUM_LEGS; i++) {
    if (fabsf(t[i].lift - pose::STAND_LIFT[i]) > 5 || fabsf(t[i].hip) > 5) {
      msg = "要先站好（stand）才能表演";
      return false;
    }
  }
  reset();
  if (name == "wave") buildWave();
  else if (name == "pushup") buildPushup();
  else if (name == "dance") buildDance();
  else if (name == "stretch") buildStretch();
  else if (name == "circle") buildCircle();
  else {
    msg = "沒有這個動作：" + name;
    return false;
  }
  g_cur = 0;
  g_settleAt = 0;
  g_active = startFrame(msg);
  return g_active;
}

void update() {
  if (g_settleAt && (int32_t)(millis() - g_settleAt) >= 0) {
    g_settleAt = 0;
    String msg;
    if (motion::engaged() && !motion::busy() && !pose::busy()) motion::settle(msg);
  }
  if (!g_active) return;
  // 姿勢指令（含過熱／低電量自動趴下）接手時，表演讓出
  if (pose::busy() || !motion::engaged()) {
    g_active = false;
    return;
  }
  if (motion::busy()) return;
  if (++g_cur < g_n) {
    String msg;
    if (!startFrame(msg)) {
      Serial.println(msg);
      g_active = false;
    }
    return;
  }
  g_active = false;
  g_settleAt = millis() + SETTLE_DELAY_MS;
}

bool busy() { return g_active; }

void cancel() {
  g_active = false;
  g_settleAt = 0;
}

}  // namespace show
