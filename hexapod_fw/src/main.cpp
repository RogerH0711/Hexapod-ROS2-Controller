// 六足機器人主韌體。開機時不會主動轉動任何舵機；USB 序列埠下文字指令，輸入 help 看指令。
// 里程碑 1：姿勢插值（all / leg）、站立／趴下、溫度監控；里程碑 2：收納／展開、BOOT 鍵；
// 里程碑 4：手機網頁（web.cpp）；里程碑 5：三腳步態（gait.cpp）。
#include <Arduino.h>
#include "bus.h"
#include "config.h"
#include "motion.h"
#include "pose.h"
#include "safety.h"
#include "web.h"
#include "gait.h"
#include "show.h"
#include "pynq_link.h"

const uint32_t DEFAULT_MS = 2000;
// HAT (A) 的 BOOT 鍵接 GPIO0（原理圖），按下為 LOW。開機時按著會進燒錄模式，所以只在開機後讀。
const int BUTTON_PIN = 0;
const uint32_t DEBOUNCE_MS = 50;

void printHelp() {
  Serial.println(
      "指令（角度單位：度。lift 0 = 水平、正 = 往上、-90 ≈ 垂直朝下；hip 0 = 正對角、正 = 順時針）\n"
      "  stand                         站起來（lift -85°，第 1 隻腳 -90°），到位後自動 settle\n"
      "  sit                           趴下（腳水平、機身貼地），到位後自動卸力\n"
      "  stow                          收納：趴下 → 髖轉 +64° → 抬腿往內收 → 卸力\n"
      "  wave / pushup / dance / stretch / circle  表演：打招呼／伏地挺身／跳舞／伸懶腰／畫圓（要先站好）\n"
      "  pushup <深度> <ms> <次數>     伏地挺身帶參數（預設 -40 450 3，保留到重開機）\n"
      "  unfold                        展開：抬腿放到水平 → 髖轉回 0° → 站起來\n"
      "  （BOOT 鍵：按一下在收納／展開之間切換）\n"
      "  status                        讀 12 顆的位置、角度、溫度、電壓\n"
      "  temps                         背景監控最近讀到的溫度、電壓（不佔總線）\n"
      "  limit <id> [min max]          讀／寫舵機內部角度限制（0..1000，斷電保存）\n"
      "  tlimit [警告 趴下]          讀／暫時改溫度門檻（測試用，重開機恢復 60/65）\n"
      "  all <lift> <hip> [ms]         6 隻腳一起平滑移到同一個角度（預設 2000ms）\n"
      "  leg <n> <lift> <hip> [ms]     只動第 n 隻腳（1..6），要先用 all 上力\n"
      "  joint <n> <lift|hip> <deg>    只動第 n 隻腳的一個關節（走路範圍內；卸力中會在原位上力）\n"
      "  sync                          等目前的動作做完才回提示字元\n"
      "  stop                          停在目前位置（仍上力）\n"
      "  kick <L|R>                    左前／右前腳踢球（要站好、停著）\n"
      "  kickcfg [aim wind strike ms]  讀／暫時改踢球參數（重開機恢復 25 20 -20 150）\n"
      "  link [on|off]                 PYNQ 指令通道（GPIO1）；開著時 USB 看不到輸出，off 恢復\n"
      "  settle                        把目標改成實際位置（站著時減少硬推發熱）\n"
      "  walk [vx vy w]                走路：前進／右移／右轉，各 -1..1；0 0 0 = 收步停下；不帶參數看狀態\n"
      "  gperiod [ms]                  讀／暫時改步態週期（600..6000，預設 1000，重開機恢復）\n"
      "  gstroke [deg]                 讀／暫時改支撐期總擺動（10..50，預設 40 = ±20°，重開機恢復）\n"
      "  gear [normal|fast]            讀／換速度檔（= 網頁一般／快）：週期、擺動、直線修正整組切換；存 NVS\n"
      "  gtrim [yaw heading]           讀／改目前這一檔的直線修正：轉向 ±0.5、方向 ±45°（負 = 往左修；存 NVS）\n"
      "  relax                         12 顆全部卸力（腳會軟掉！）\n"
      "安全：60°C 警告並擋住 stand/unfold/all/leg；65°C 自動趴下；全部低於 55°C 解除");
}

void printStatus() {
  for (int i = 0; i < NUM_LEGS; i++) {
    Serial.printf("第 %d 隻腳:", i + 1);
    for (const JointCfg *c : {&LIFT[i], &HIP[i]}) {
      int16_t pos;
      uint8_t t;
      uint16_t mv;
      if (!bus::readPos(c->id, pos)) {
        Serial.printf("  %s ID %u 無回應", c == &LIFT[i] ? "抬腿" : "髖", c->id);
        continue;
      }
      Serial.printf("  %s ID %u pos=%d (%+.1f°)", c == &LIFT[i] ? "抬腿" : "髖", c->id, pos,
                    (pos - 500) * c->sign * DEG_PER_UNIT);
      if (bus::readTemp(c->id, t)) Serial.printf(" %u°C", t);
      if (bus::readVin(c->id, mv)) Serial.printf(" %.2fV", mv / 1000.0f);
    }
    Serial.println();
  }
  Serial.println("角度：抬腿 + = 往上；髖 + = 從上往下看順時針");
  Serial.printf("狀態：%s%s\n", motion::engaged() ? "上力" : "卸力", motion::busy() ? "，移動中" : "");
}

void startMove(const LegAngles target[NUM_LEGS], uint32_t ms) {
  String msg;
  bool ok = motion::start(target, ms, msg);
  if (msg.length()) Serial.println(msg);
  if (ok) Serial.printf("開始移動，%u ms\n", ms);
}

// USB 指令和網頁共用：stand / sit / stow / unfold / stop / relax，以及表演動作名稱
// （wave / pushup / dance / stretch），回傳要顯示的訊息
String poseAction(const String &cmd) {
  if (show::isShow(cmd)) {
    String msg;
    return show::play(cmd, msg) ? "表演：" + cmd : msg;
  }
  if ((cmd == "stand" || cmd == "unfold") && safety::locked())
    return safety::lockMessage() + "；可以趴下、收納或卸力";
  gait::halt();  // 姿勢指令都會打斷走路和表演
  show::cancel();
  String msg;
  bool ok;
  const char *what;
  if (cmd == "stand") ok = pose::stand(msg), what = "站起來";
  else if (cmd == "sit") ok = pose::sit(msg), what = "趴下";
  else if (cmd == "stow") ok = pose::stow(msg), what = "收納";
  else if (cmd == "unfold") ok = pose::unfold(msg), what = "展開";
  else if (cmd == "stop") {
    pose::cancel();
    motion::stop();
    return "停止";
  } else if (cmd == "relax") {
    pose::cancel();
    motion::relax();
    return "全部卸力";
  } else {
    return "看不懂的指令：" + cmd;
  }
  if (!ok) return msg;
  return msg.length() ? String(what) + "（" + msg + "）" : String(what);
}

// USB 指令和網頁共用：單獨調一個關節。leg 1..6，hip = false 是抬腿；走路、表演、姿勢動作中不行
String jointAction(int leg, bool hip, float deg) {
  if (leg < 1 || leg > NUM_LEGS) return "腳的編號要 1..6";
  if (safety::locked()) return safety::lockMessage() + "；可以趴下、收納或卸力";
  if (gait::walking()) return "走路中，先放開搖桿、等停下來再調";
  if (show::busy()) return "表演中，等做完再調";
  // 只擋姿勢流程（站立、趴下…）。單純的插值移動（例如上一次單顆調整還沒到位）可以直接改目標：
  // motion::start 會從目前的中間點平滑接過去，網頁按住 ±5° 連續調整時靠這個
  if (pose::busy()) return "姿勢動作中，等做完再調";
  pose::cancel();
  String msg;
  motion::moveJoint((hip ? NUM_LEGS : 0) + leg - 1, deg, msg);
  return msg;
}

// USB 指令和網頁共用：vx 前進、vy 右移、w 右轉，各 -1..1；全 0 = 收步停下
String walkAction(float vx, float vy, float w, bool fromWeb) {
  String msg;
  if (show::busy()) return "表演中，等做完再走";
  if (!gait::command(vx, vy, w, fromWeb, msg)) return msg;
  return gait::walking() ? "走路" : "停著";
}

void onButton() {
  if (pose::busy()) {
    Serial.println("\n[按鍵] 動作中，忽略");
    return;
  }
  if (safety::locked() && pose::stowed()) {
    Serial.printf("\n[按鍵] %s，不展開\n", safety::lockMessage().c_str());
    return;
  }
  gait::halt();
  show::cancel();
  String msg;
  bool ok = pose::toggleStow(msg);
  Serial.printf("\n[按鍵] %s%s\n", msg.c_str(), ok ? "" : "（失敗）");
}

void pollButton() {
  static bool stable = HIGH, last = HIGH;
  static uint32_t changedAt = 0;
  bool now = digitalRead(BUTTON_PIN);
  if (now != last) {
    last = now;
    changedAt = millis();
  }
  if (now != stable && millis() - changedAt >= DEBOUNCE_MS) {
    stable = now;
    if (stable == LOW) onButton();
  }
}

void tick() {
  gait::update();
  show::update();
  motion::update();
  pose::update();
  safety::update();
  pollButton();
  web::update();
  pynq::update();
}

void handleLine(char *line) {
  char *argv[6];
  int argc = 0;
  for (char *tok = strtok(line, " "); tok && argc < 6; tok = strtok(nullptr, " ")) argv[argc++] = tok;
  if (argc == 0) return;
  String cmd(argv[0]);

  if (cmd == "link") {
    if (argc >= 2) pynq::setEnabled(!strcmp(argv[1], "on"));
    pynq::print();
    return;
  }
  if (cmd == "kick") {
    String msg;
    bool ok = argc >= 2 && show::kick(argv[1][0], msg);
    Serial.println(argc < 2 ? "用法：kick <L|R>" : ok ? msg : msg + "（沒踢）");
    return;
  }
  if (cmd == "kickcfg") {
    if (argc >= 5) show::setKick(atof(argv[1]), atof(argv[2]), atof(argv[3]), atoi(argv[4]));
    else if (argc > 1) Serial.println("用法：kickcfg <aim> <wind> <strike> <ms>");
    Serial.println(show::kickConfig());
    return;
  }
  if (cmd == "joint") {
    if (argc < 4 || (strcmp(argv[2], "lift") && strcmp(argv[2], "hip"))) {
      Serial.println("用法：joint <腳 1..6> <lift|hip> <角度>");
      return;
    }
    Serial.println(jointAction(atoi(argv[1]), !strcmp(argv[2], "hip"), atof(argv[3])));
    return;
  }
  if ((cmd == "all" || cmd == "leg") && safety::locked()) {
    Serial.printf("%s；可以用 sit / stow / relax\n", safety::lockMessage().c_str());
    return;
  }
  // 手動動作會打斷正在跑的姿勢流程，不然流程會接著做下一步
  if (cmd == "all" || cmd == "leg") {
    pose::cancel();
    gait::halt();
    show::cancel();
  }

  String msg;
  if (cmd == "help" || cmd == "?") {
    printHelp();
  } else if (cmd == "stand" || cmd == "sit" || cmd == "stow" || cmd == "unfold" || cmd == "stop" ||
             cmd == "relax" || show::isShow(cmd)) {
    // pushup 可以帶參數實驗：pushup <深度> <ms> <次數>，設定會保留到重開機（網頁按鈕也用這組）
    if (cmd == "pushup" && argc >= 4) show::setPushup(atof(argv[1]), atoi(argv[2]), atoi(argv[3]));
    Serial.println(poseAction(cmd));
  } else if (cmd == "temps") {
    safety::print();
  } else if (cmd == "limit" && argc >= 2) {
    int id = atoi(argv[1]);
    if (argc >= 4) {
      int lo = atoi(argv[2]), hi = atoi(argv[3]);
      if (lo < 0 || hi > 1000 || lo >= hi) {
        Serial.println("需 0 <= min < max <= 1000");
        return;
      }
      bus::writeAngleLimit(id, lo, hi);
      delay(50);
    }
    uint16_t lo, hi;
    if (bus::readAngleLimit(id, lo, hi)) Serial.printf("ID %d limit: %u..%u\n", id, lo, hi);
    else Serial.println("無回應");
  } else if (cmd == "tlimit") {
    if (argc >= 3) {
      int w = atoi(argv[1]), s = atoi(argv[2]);
      if (w < 30 || s <= w || s > 68) {
        Serial.println("需 30 <= 警告 < 趴下 <= 68（舵機 70°C 會自己卸力）");
        return;
      }
      safety::setThresholds(w, s);
    }
    uint8_t w, s;
    safety::thresholds(w, s);
    Serial.printf("溫度門檻：%u°C 警告、%u°C 趴下、%u°C 以下解除\n", w, s, w - 5);
  } else if (cmd == "status") {
    printStatus();
  } else if (cmd == "all" && argc >= 3) {
    LegAngles t[NUM_LEGS];
    for (auto &a : t) a = {(float)atof(argv[1]), (float)atof(argv[2])};
    startMove(t, argc >= 4 ? atoi(argv[3]) : DEFAULT_MS);
  } else if (cmd == "leg" && argc >= 4) {
    int n = atoi(argv[1]);
    if (n < 1 || n > NUM_LEGS) {
      Serial.println("腳的編號要 1..6");
      return;
    }
    if (!motion::engaged()) {
      Serial.println("還沒上力，先用 all 讓 6 隻腳就位");
      return;
    }
    LegAngles t[NUM_LEGS];
    motion::target(t);
    t[n - 1] = {(float)atof(argv[2]), (float)atof(argv[3])};
    startMove(t, argc >= 5 ? atoi(argv[4]) : DEFAULT_MS);
  } else if (cmd == "walk") {
    if (argc >= 4) Serial.println(walkAction(atof(argv[1]), atof(argv[2]), atof(argv[3]), false));
    gait::print();
  } else if (cmd == "gperiod") {
    if (argc >= 2) gait::setPeriod(atof(argv[1]));
    Serial.printf("步態週期 %.0f ms\n", gait::period());
  } else if (cmd == "gstroke") {
    if (argc >= 2) gait::setStroke(atof(argv[1]));
    Serial.printf("支撐期總擺動 %.0f°（= ±%.1f°）\n", gait::stroke(), gait::stroke() / 2);
  } else if (cmd == "gear") {
    if (argc >= 2) {
      if (!strcmp(argv[1], "fast") || !strcmp(argv[1], "快")) gait::setGear(gait::GEAR_FAST);
      else if (!strcmp(argv[1], "normal") || !strcmp(argv[1], "一般")) gait::setGear(gait::GEAR_NORMAL);
      else Serial.println("gear normal 或 gear fast");
    }
    Serial.printf("速度檔：%s（週期 %.0f ms、擺動 %.0f°、直線修正 %.3f / %.1f°）\n", gait::gearName(gait::gear()),
                  gait::period(), gait::stroke(), gait::trim(), gait::heading());
  } else if (cmd == "gtrim") {
    if (argc >= 3) gait::setTrim(atof(argv[1]), atof(argv[2]));
    Serial.printf("直線修正（%s 檔）：轉向 %.3f、方向 %.1f°（負 = 往左修；存 NVS）\n", gait::gearName(gait::gear()),
                  gait::trim(), gait::heading());
  } else if (cmd == "sync") {
    while (motion::busy() || pose::busy() || show::busy()) tick();
  } else if (cmd == "settle") {
    bool ok = motion::settle(msg);
    if (msg.length()) Serial.println(msg);
    if (ok) Serial.println("目標已改成實際位置");
  } else {
    Serial.println("看不懂的指令，輸入 help");
  }
}

void setup() {
  Serial.begin(115200);
  bus::begin();
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  delay(500);
  Serial.println("\n六足主韌體（里程碑 5：步態）");
  printHelp();
  gait::begin();
  web::begin(poseAction, walkAction, jointAction);
  pynq::begin(walkAction, show::kick, show::busy);  // 最後才接，開機訊息在 USB 還看得到
  Serial.print("> ");
}

void loop() {
  static char line[96];
  static size_t len = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r' || ch == '\n') {
      if (len == 0) continue;
      line[len] = 0;
      len = 0;
      handleLine(line);
      Serial.print("> ");
    } else if (len < sizeof(line) - 1) {
      line[len++] = ch;
    }
  }
  tick();
}
