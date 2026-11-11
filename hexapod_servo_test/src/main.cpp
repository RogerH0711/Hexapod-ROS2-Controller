// 第一階段驗證韌體：用 USB 序列埠下文字指令，ESP32 轉成幻爾 bus servo 協定控制 HTD-45H。
// 協定：0x55 0x55 | ID | LEN | CMD | PRM... | CHK，LEN = 參數數 + 3，CHK = ~(ID+LEN+CMD+PRM...)
// 開機時不會主動轉動任何舵機。輸入 help 看指令。
#include <Arduino.h>

#ifndef BUS_RX_PIN
#define BUS_RX_PIN 18
#endif
#ifndef BUS_TX_PIN
#define BUS_TX_PIN 19
#endif
#ifndef BUS_BAUD
#define BUS_BAUD 115200
#endif

HardwareSerial BusSerial(2);

enum : uint8_t {
  CMD_MOVE_TIME_WRITE = 1,
  CMD_MOVE_STOP = 12,
  CMD_ID_WRITE = 13,
  CMD_ID_READ = 14,
  CMD_ANGLE_OFFSET_ADJUST = 17,
  CMD_ANGLE_OFFSET_WRITE = 18,
  CMD_ANGLE_OFFSET_READ = 19,
  CMD_ANGLE_LIMIT_WRITE = 20,
  CMD_ANGLE_LIMIT_READ = 21,
  CMD_VIN_LIMIT_WRITE = 22,
  CMD_VIN_LIMIT_READ = 23,
  CMD_TEMP_MAX_LIMIT_WRITE = 24,
  CMD_TEMP_MAX_LIMIT_READ = 25,
  CMD_TEMP_READ = 26,
  CMD_VIN_READ = 27,
  CMD_POS_READ = 28,
  CMD_MODE_WRITE = 29,
  CMD_MODE_READ = 30,
  CMD_LOAD_WRITE = 31,
};
const uint8_t BROADCAST_ID = 254;
const uint32_t REPLY_TIMEOUT_MS = 30;
const int CHECK_MAX_ERR = 5;     // check 時空載定位誤差上限（約 1.2°）
// HTD-45H 出廠 85（實測，與協定 PDF 一致）；開發期統一改 70，等軟體溫度監控完成、實測溫度後再調
const uint8_t CHECK_TMAX = 70;

bool g_debug = false;  // true 時印出收發的原始 bytes

void dumpHex(const char *tag, const uint8_t *b, size_t n) {
  Serial.print(tag);
  for (size_t i = 0; i < n; i++) Serial.printf(" %02X", b[i]);
  Serial.println();
}

void sendPacket(uint8_t id, uint8_t cmd, const uint8_t *prm, uint8_t n) {
  uint8_t buf[16];
  buf[0] = buf[1] = 0x55;
  buf[2] = id;
  buf[3] = n + 3;
  buf[4] = cmd;
  uint8_t sum = id + buf[3] + cmd;
  for (uint8_t i = 0; i < n; i++) {
    buf[5 + i] = prm[i];
    sum += prm[i];
  }
  buf[5 + n] = ~sum;
  while (BusSerial.available()) BusSerial.read();  // 清掉舊資料
  BusSerial.write(buf, 6 + n);
  BusSerial.flush();  // 等送完，才開始等回覆
  if (g_debug) dumpHex("TX", buf, 6 + n);
}

// 等待指定 ID/CMD、參數數為 nPrm 的回覆封包。
// 半雙工電路若把自己送出的 bytes 回送（echo），echo 的 LEN 與回覆不同，會被自動略過。
bool readReply(uint8_t id, uint8_t cmd, uint8_t *prm, uint8_t nPrm) {
  uint8_t buf[16];
  size_t len = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < REPLY_TIMEOUT_MS) {
    if (!BusSerial.available()) continue;
    uint8_t c = BusSerial.read();
    if (len < 2) {  // 對齊 header
      if (c == 0x55) buf[len++] = c;
      else len = 0;
      continue;
    }
    buf[len++] = c;
    if (len >= 4 && (buf[3] < 3 || buf[3] > 10)) {  // 長度不合理，重新同步
      len = 0;
      continue;
    }
    if (len < 4 || len < (size_t)buf[3] + 3) continue;

    // 收到一個完整封包
    if (g_debug) dumpHex("RX", buf, len);
    uint8_t sum = 0;
    for (size_t i = 2; i < len - 1; i++) sum += buf[i];
    bool ok = (uint8_t)~sum == buf[len - 1];
    bool match = (id == BROADCAST_ID || buf[2] == id) && buf[4] == cmd && buf[3] == nPrm + 3;
    if (ok && match) {
      memcpy(prm, &buf[5], nPrm);
      return true;
    }
    if (g_debug && !ok) Serial.println("  (checksum 錯誤，略過)");
    len = 0;
  }
  return false;
}

bool query(uint8_t id, uint8_t cmd, uint8_t *prm, uint8_t nPrm) {
  sendPacket(id, cmd, nullptr, 0);
  return readReply(id, cmd, prm, nPrm);
}

bool readPos(uint8_t id, int16_t &pos) {
  uint8_t p[2];
  if (!query(id, CMD_POS_READ, p, 2)) return false;
  pos = (int16_t)(p[0] | (p[1] << 8));  // 有號數，可能略小於 0
  return true;
}

bool readVin(uint8_t id, uint16_t &mv) {
  uint8_t p[2];
  if (!query(id, CMD_VIN_READ, p, 2)) return false;
  mv = p[0] | (p[1] << 8);
  return true;
}

bool readTemp(uint8_t id, uint8_t &c) { return query(id, CMD_TEMP_READ, &c, 1); }

void moveTo(uint8_t id, int pos, int ms) {
  pos = constrain(pos, 0, 1000);
  ms = constrain(ms, 0, 30000);
  uint8_t p[4] = {(uint8_t)pos, (uint8_t)(pos >> 8), (uint8_t)ms, (uint8_t)(ms >> 8)};
  sendPacket(id, CMD_MOVE_TIME_WRITE, p, 4);
}

void setLoad(uint8_t id, bool on) {
  uint8_t p = on ? 1 : 0;
  sendPacket(id, CMD_LOAD_WRITE, &p, 1);
}

// 角度限制（cmd 20/21）、電壓限制（cmd 22/23）都是 min/max 兩個 uint16，存在舵機內部（斷電保存）。
// 超出角度限制的指令舵機自己會擋，不依賴上層程式。
bool readRange(uint8_t id, uint8_t cmd, uint16_t &lo, uint16_t &hi) {
  uint8_t p[4];
  if (!query(id, cmd, p, 4)) return false;
  lo = p[0] | (p[1] << 8);
  hi = p[2] | (p[3] << 8);
  return true;
}

void writeRange(uint8_t id, uint8_t cmd, uint16_t lo, uint16_t hi) {
  uint8_t p[4] = {(uint8_t)lo, (uint8_t)(lo >> 8), (uint8_t)hi, (uint8_t)(hi >> 8)};
  sendPacket(id, cmd, p, 4);
}

// 角度偏差 -125..125 對應 -30°..30°。ADJUST 立即生效但斷電不保存，要再送 OFFSET_WRITE 才會存。
bool readOffset(uint8_t id, int8_t &off) {
  uint8_t p;
  if (!query(id, CMD_ANGLE_OFFSET_READ, &p, 1)) return false;
  off = (int8_t)p;
  return true;
}

// 0 = 位置（舵機）模式，1 = 馬達模式
bool readMode(uint8_t id, uint8_t &mode) {
  uint8_t p[4];
  if (!query(id, CMD_MODE_READ, p, 4)) return false;
  mode = p[0];
  return true;
}

int posToDeg10(int pos) { return pos * 2400 / 1000; }  // 0.1° 為單位，避免浮點

void printInfo(uint8_t id) {
  int16_t pos;
  uint16_t mv;
  uint8_t t;
  if (!readPos(id, pos)) {
    Serial.printf("ID %u: 無回應\n", id);
    return;
  }
  Serial.printf("ID %u: pos=%d (%.1f°)", id, pos, posToDeg10(pos) / 10.0f);
  if (readVin(id, mv)) Serial.printf("  vin=%.2fV", mv / 1000.0f);
  if (readTemp(id, t)) Serial.printf("  temp=%u°C", t);
  Serial.println();
}

void scan(int from, int to) {
  Serial.printf("掃描 ID %d..%d ...\n", from, to);
  int found = 0;
  for (int id = from; id <= to; id++) {
    int16_t pos;
    if (readPos(id, pos)) {
      found++;
      printInfo(id);
    }
  }
  Serial.printf("共找到 %d 顆\n", found);
}

void sweep(uint8_t id, int center, int amp, int cycles) {
  Serial.printf("ID %u 擺動：%d ± %d，%d 次\n", id, center, amp, cycles);
  moveTo(id, center, 800);
  delay(900);
  for (int i = 0; i < cycles; i++) {
    moveTo(id, center + amp, 600);
    delay(700);
    moveTo(id, center - amp, 600);
    delay(700);
  }
  moveTo(id, center, 600);
  delay(700);
  printInfo(id);
}

// 單顆驗收：讀出設定值，再到 250/500/750 量定位誤差，最後停在 500。
// 結果印成一行 CHECK key=value，給 host/bus.py 寫進 CSV。
void check(uint8_t id) {
  int16_t pos;
  if (!readPos(id, pos)) {
    Serial.printf("CHECK id=%u result=NORESP\n", id);
    return;
  }
  uint8_t mode = 255, tmax = 0, temp = 0;
  int8_t off = 0;
  uint16_t alo = 0, ahi = 0, vlo = 0, vhi = 0, mv = 0;
  bool okMode = readMode(id, mode);
  bool okOff = readOffset(id, off);
  bool okLim = readRange(id, CMD_ANGLE_LIMIT_READ, alo, ahi);
  bool okVlim = readRange(id, CMD_VIN_LIMIT_READ, vlo, vhi);
  bool okTmax = query(id, CMD_TEMP_MAX_LIMIT_READ, &tmax, 1);
  readVin(id, mv);
  readTemp(id, temp);

  String fail;
  auto addFail = [&fail](const char *why) {
    if (fail.length()) fail += ',';
    fail += why;
  };
  if (!okMode || mode != 0) addFail("mode");
  if (!okOff || off != 0) addFail("offset");
  if (!okLim || alo != 0 || ahi != 1000) addFail("limit");
  if (!okVlim) addFail("vlim");
  if (!okTmax || tmax != CHECK_TMAX) addFail("tmax");

  // 馬達模式下位置指令沒有意義，不動
  const int targets[3] = {250, 500, 750};
  int err[3] = {0, 0, 0};
  if (okMode && mode == 0) {
    setLoad(id, true);
    for (int i = 0; i < 3; i++) {
      // 沒上力時軸可能被轉到範圍外（讀到 >1000），依距離放慢，約 3ms/單位
      int ms = max(600, abs(pos - targets[i]) * 3);
      moveTo(id, targets[i], ms);
      delay(ms + 300);
      if (!readPos(id, pos)) {
        addFail("noresp");
        break;
      }
      err[i] = pos - targets[i];
      if (abs(err[i]) > CHECK_MAX_ERR) addFail("err");
    }
    moveTo(id, 500, 600);
    delay(700);
    // 上力停著會在目標附近來回微調、慢慢發熱；卸力後軸仍留在 500
    setLoad(id, false);
  }

  Serial.printf(
      "CHECK id=%u mode=%u offset=%d lim=%u-%u vlim=%u-%u tmax=%u vin=%.2f temp=%u "
      "err250=%d err500=%d err750=%d result=%s fail=%s\n",
      id, mode, off, alo, ahi, vlo, vhi, tmax, mv / 1000.0f, temp, err[0], err[1], err[2],
      fail.length() ? "FAIL" : "PASS", fail.c_str());
}

void printHelp() {
  Serial.println(
      "指令（pos 0..1000 對應 0..240°；ms 為移動時間）\n"
      "  scan [from] [to]        掃描 ID（預設 0..20）\n"
      "  info <id>               讀位置/電壓/溫度\n"
      "  move <id> <pos> [ms]    移到位置（預設 1000ms）\n"
      "  deg <id> <deg> [ms]     以角度移動\n"
      "  multi <ms> <id:pos>...  多顆同時移動，例：multi 800 1:400 2:500 3:600\n"
      "  sweep <id> [center] [amp] [n]  來回擺動測試（預設 500 100 3）\n"
      "  stop <id>               停止移動\n"
      "  load <id> <0|1>         0=卸力（可手轉） 1=上力\n"
      "  limit <id>              讀角度限制\n"
      "  limit <id> <min> <max>  寫角度限制（0..1000，斷電保存）\n"
      "  tmax <id> [°C]          讀／寫過溫保護溫度（50..100，HTD-45H 出廠 85）\n"
      "  vlimit <id> [min max]   讀／寫電壓限制（mV，斷電保存）\n"
      "  offset <id> [v]         讀／調整角度偏差（-125..125 ≈ ±30°，立即生效但未儲存）\n"
      "  offsave <id>            儲存目前的角度偏差（斷電保存）\n"
      "  mode <id> [0]           讀模式／切回位置模式\n"
      "  check <id>              驗收：讀設定值、到 250/500/750 量誤差，最後停在 500 並卸力\n"
      "  readid                  讀 ID（總線上只能接 1 顆！）\n"
      "  setid <old> <new>       改 ID（總線上只能接 1 顆！）\n"
      "  debug <0|1>             顯示原始收發 bytes\n"
      "  id 可用 254 = 廣播（全部舵機）");
}

void handleLine(char *line) {
  char cmd[16] = {0};
  int a = -1, b = -1, c = -1, d = -1;
  int n = sscanf(line, "%15s %d %d %d %d", cmd, &a, &b, &c, &d);
  if (n < 1) return;
  String s(cmd);

  if (s == "help" || s == "?") {
    printHelp();
  } else if (s == "scan") {
    scan(n >= 2 ? a : 0, n >= 3 ? b : 20);
  } else if (s == "info" && n >= 2) {
    printInfo(a);
  } else if (s == "move" && n >= 3) {
    moveTo(a, b, n >= 4 ? c : 1000);
    Serial.printf("ID %d -> %d\n", a, constrain(b, 0, 1000));
  } else if (s == "deg" && n >= 3) {
    int pos = lroundf(b * 1000.0f / 240.0f);
    moveTo(a, pos, n >= 4 ? c : 1000);
    Serial.printf("ID %d -> %d° (pos %d)\n", a, b, constrain(pos, 0, 1000));
  } else if (s == "multi" && n >= 2) {
    // multi <ms> id:pos id:pos ...
    char *tok = strtok(line, " ");  // "multi"
    tok = strtok(nullptr, " ");     // ms
    int ms = atoi(tok);
    while ((tok = strtok(nullptr, " ")) != nullptr) {
      int id, pos;
      if (sscanf(tok, "%d:%d", &id, &pos) == 2) {
        moveTo(id, pos, ms);
        Serial.printf("ID %d -> %d\n", id, pos);
      }
    }
  } else if (s == "sweep" && n >= 2) {
    sweep(a, n >= 3 ? b : 500, n >= 4 ? c : 100, n >= 5 ? d : 3);
  } else if (s == "stop" && n >= 2) {
    sendPacket(a, CMD_MOVE_STOP, nullptr, 0);
  } else if (s == "load" && n >= 3) {
    setLoad(a, b != 0);
    Serial.printf("ID %d %s\n", a, b ? "上力" : "卸力");
  } else if (s == "limit" && n == 2) {
    uint16_t lo, hi;
    if (readRange(a, CMD_ANGLE_LIMIT_READ, lo, hi))
      Serial.printf("ID %d limit: %u..%u (%.1f°..%.1f°)\n", a, lo, hi, posToDeg10(lo) / 10.0f,
                    posToDeg10(hi) / 10.0f);
    else Serial.println("無回應");
  } else if (s == "limit" && n >= 4) {
    if (b < 0 || c > 1000 || b >= c) {
      Serial.println("需 0 <= min < max <= 1000");
      return;
    }
    writeRange(a, CMD_ANGLE_LIMIT_WRITE, b, c);
    delay(50);
    uint16_t lo, hi;
    if (readRange(a, CMD_ANGLE_LIMIT_READ, lo, hi) && lo == b && hi == c)
      Serial.printf("ID %d limit 已設為 %u..%u\n", a, lo, hi);
    else Serial.println("寫入後讀回不符，請再用 limit <id> 確認");
  } else if (s == "vlimit" && n == 2) {
    uint16_t lo, hi;
    if (readRange(a, CMD_VIN_LIMIT_READ, lo, hi))
      Serial.printf("ID %d vlimit: %u..%u mV\n", a, lo, hi);
    else Serial.println("無回應");
  } else if (s == "vlimit" && n >= 4) {
    if (b < 4500 || c > 14000 || b >= c) {
      Serial.println("需 4500 <= min < max <= 14000（mV）");
      return;
    }
    writeRange(a, CMD_VIN_LIMIT_WRITE, b, c);
    delay(50);
    uint16_t lo, hi;
    if (readRange(a, CMD_VIN_LIMIT_READ, lo, hi) && lo == b && hi == c)
      Serial.printf("ID %d vlimit 已設為 %u..%u mV\n", a, lo, hi);
    else Serial.println("寫入後讀回不符（舵機可能不接受這個範圍），請再用 vlimit <id> 確認");
  } else if (s == "offset" && n == 2) {
    int8_t off;
    if (readOffset(a, off)) Serial.printf("ID %d offset=%d (%.1f°)\n", a, off, off * 0.24f);
    else Serial.println("無回應");
  } else if (s == "offset" && n >= 3) {
    if (b < -125 || b > 125) {
      Serial.println("需在 -125..125（約 ±30°）");
      return;
    }
    uint8_t p = (uint8_t)(int8_t)b;
    sendPacket(a, CMD_ANGLE_OFFSET_ADJUST, &p, 1);
    delay(50);
    int8_t off;
    if (readOffset(a, off)) Serial.printf("ID %d offset=%d（未儲存，要保存請用 offsave）\n", a, off);
    else Serial.println("無回應");
  } else if (s == "offsave" && n >= 2) {
    sendPacket(a, CMD_ANGLE_OFFSET_WRITE, nullptr, 0);
    delay(50);
    int8_t off;
    if (readOffset(a, off)) Serial.printf("ID %d offset=%d 已儲存\n", a, off);
    else Serial.println("無回應");
  } else if (s == "mode" && n == 2) {
    uint8_t m;
    if (readMode(a, m)) Serial.printf("ID %d mode=%u（%s）\n", a, m, m == 0 ? "位置模式" : "馬達模式");
    else Serial.println("無回應");
  } else if (s == "mode" && n >= 3) {
    if (b != 0) {  // 馬達模式會讓舵機連續旋轉，測試韌體不提供
      Serial.println("只支援切回位置模式：mode <id> 0");
      return;
    }
    uint8_t p[4] = {0, 0, 0, 0};
    sendPacket(a, CMD_MODE_WRITE, p, 4);
    delay(50);
    uint8_t m;
    if (readMode(a, m)) Serial.printf("ID %d mode=%u\n", a, m);
    else Serial.println("無回應");
  } else if (s == "check" && n >= 2) {
    check(a);
  } else if (s == "tmax" && n >= 2) {
    if (n >= 3) {
      if (b < 50 || b > 100) {
        Serial.println("需在 50..100");
        return;
      }
      uint8_t t = b;
      sendPacket(a, CMD_TEMP_MAX_LIMIT_WRITE, &t, 1);
      delay(50);
    }
    uint8_t t;
    if (query(a, CMD_TEMP_MAX_LIMIT_READ, &t, 1)) Serial.printf("ID %d 過溫保護 %u°C\n", a, t);
    else Serial.println("無回應");
  } else if (s == "readid") {
    uint8_t id;
    if (query(BROADCAST_ID, CMD_ID_READ, &id, 1)) Serial.printf("ID = %u\n", id);
    else Serial.println("無回應");
  } else if (s == "setid" && n >= 3) {
    if (b < 0 || b > 253) {
      Serial.println("新 ID 需在 0..253");
      return;
    }
    uint8_t nid = b;
    sendPacket(a, CMD_ID_WRITE, &nid, 1);
    delay(50);
    int16_t pos;
    Serial.println(readPos(nid, pos) ? "改 ID 成功" : "改完讀不到新 ID，請 scan 確認");
  } else if (s == "debug" && n >= 2) {
    g_debug = a != 0;
    Serial.printf("debug %s\n", g_debug ? "on" : "off");
  } else {
    Serial.println("看不懂的指令，輸入 help");
  }
}

void setup() {
  Serial.begin(115200);
  BusSerial.begin(BUS_BAUD, SERIAL_8N1, BUS_RX_PIN, BUS_TX_PIN);
  delay(500);
  Serial.printf("\nHTD-45H 測試韌體，bus RX=%d TX=%d @ %d\n", BUS_RX_PIN, BUS_TX_PIN, BUS_BAUD);
  printHelp();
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
}
