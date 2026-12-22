#include "pynq_link.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_rom_gpio.h"
#include "soc/gpio_sig_map.h"

#include "config.h"
#include "gait.h"
#include "motion.h"
#include "pose.h"
#include "safety.h"
#include "show.h"

namespace pynq {
namespace {

const uart_port_t PORT = UART_NUM_1;
const gpio_num_t PIN = GPIO_NUM_1;
const int BAUD = 115200;

WalkFn g_walk = nullptr;
KickFn g_kick = nullptr;
BusyFn g_busy = nullptr;
bool g_installed = false, g_on = false;
uint32_t g_lines = 0, g_walks = 0, g_errs = 0, g_echoBad = 0, g_overflow = 0;

// 同一隻腳 TX、RX 都接 UART1：開汲極輸出 + 輸入，經 GPIO matrix 接線。
// （uart_set_pin() 會把 RX 腳設成只能輸入，所以手動接）
void attach() {
  Serial.flush();  // USB 還沒印完的字先送完，免得半行字跑到 PYNQ 那邊
  esp_rom_gpio_pad_select_gpio(PIN);
  gpio_set_level(PIN, 1);
  gpio_set_direction(PIN, GPIO_MODE_INPUT_OUTPUT_OD);
  gpio_set_pull_mode(PIN, GPIO_PULLUP_ONLY);
  esp_rom_gpio_connect_out_signal(PIN, U1TXD_OUT_IDX, false, false);
  esp_rom_gpio_connect_in_signal(PIN, U1RXD_IN_IDX, false);
  uart_flush_input(PORT);
}

// 把 GPIO1 還給 UART0 TX（USB 序列埠輸出）
void detach() {
  uart_wait_tx_done(PORT, pdMS_TO_TICKS(50));
  gpio_set_direction(PIN, GPIO_MODE_OUTPUT);
  esp_rom_gpio_connect_out_signal(PIN, U0TXD_OUT_IDX, false, false);
}

// 送一行回覆，再把自己的回音讀掉；回音不一致 = 同時有人在講話
void reply(const String &s) {
  String line = s + "\n";
  size_t n = line.length();
  uart_write_bytes(PORT, line.c_str(), n);
  uart_wait_tx_done(PORT, pdMS_TO_TICKS(100));
  static uint8_t back[200];
  size_t want = min(n, sizeof(back));
  int got = uart_read_bytes(PORT, back, want, pdMS_TO_TICKS(20));
  if (got != (int)want || memcmp(back, line.c_str(), want) != 0) g_echoBad++;
}

// 鎖定中（過熱／電量過低）被擋下的指令，回固定的英文代碼，PYNQ 端才好判斷（中文原因 PYNQ 看不懂）
String lockErr() {
  if (!strcmp(safety::lockReason(), "過熱")) return "ERR LOCK HOT " + String(safety::maxTemp());
  return "ERR LOCK BAT " + String(safety::batteryV(), 2);
}

String walk(float vx, float w) {
  String r = g_walk(vx, 0, w, true);
  if (r == "走路") return "OK WALK";
  if (r == "停著") return "OK IDLE";
  g_errs++;
  if (safety::locked()) return lockErr();
  return "ERR " + r;
}

// T 0：整體狀態；T 1 / T 2：第 1–3 / 4–6 隻腳。分三段是因為 PYNQ 的 UART Lite 接收 FIFO 只有
// 16 bytes、Python 輪詢讀，一行越短越不怕漏字；每段約 70 字元（115200 下約 6 ms）。
// 只讀 safety 背景監控已經存好的值，不佔總線。
//   T0 eng=1 mode=IDLE lock=- bat=11.08 pct=29 max=40 warn=60 sit=65 gear=N   （gear：N 一般、F 快）
//   T1 1:-90.0:40 2:-0.2:35 4:-85.0:41 3:0.0:36 5:... 6:...   （ID:角度:溫度，抬腿、髖交替；沒讀到是 -）
String telemetry(int part) {
  if (part == 0) {
    const char *mode = show::busy() ? "SHOW" : gait::walking() ? "WALK" : (pose::busy() || motion::busy()) ? "BUSY" : "IDLE";
    const char *lock = !safety::locked() ? "-" : !strcmp(safety::lockReason(), "過熱") ? "HOT" : "BAT";
    uint8_t warn, sit;
    safety::thresholds(warn, sit);
    return String("T0 eng=") + (motion::engaged() ? 1 : 0) + " mode=" + mode + " lock=" + lock +
           " bat=" + String(safety::batteryV(), 2) + " pct=" + safety::batteryPct() + " max=" + safety::maxTemp() +
           " warn=" + warn + " sit=" + sit + " gear=" + (gait::gear() == gait::GEAR_FAST ? "F" : "N");
  }
  String r = "T" + String(part);
  for (int leg = (part - 1) * 3; leg < part * 3; leg++) {
    for (int k = 0; k < 2; k++) {
      int j = k == 0 ? leg : NUM_LEGS + leg;  // 0..5 抬腿、6..11 髖
      const JointCfg &c = motion::joint(j);
      int16_t p;
      r += " " + String(c.id) + ":" + (safety::pos(j, p) ? String(motion::posToDeg(c, p), 1) : String("-")) + ":";
      uint8_t t = safety::temp(j);
      r += t ? String(t) : String("-");
    }
  }
  return r;
}

void handle(char *line) {
  g_lines++;
  char *argv[4];
  int argc = 0;
  for (char *tok = strtok(line, " "); tok && argc < 4; tok = strtok(nullptr, " ")) argv[argc++] = tok;
  if (argc == 0) return;

  if (!strcmp(argv[0], "PING")) {
    reply("PONG");
  } else if (!strcmp(argv[0], "W")) {
    char *e1 = nullptr, *e2 = nullptr;
    float vx = argc >= 3 ? strtof(argv[1], &e1) : 0, w = argc >= 3 ? strtof(argv[2], &e2) : 0;
    if (argc < 3 || *e1 || *e2 || isnan(vx) || isnan(w)) {
      g_errs++;
      reply("ERR ARGS");
      return;
    }
    g_walks++;
    reply(walk(vx, w));
  } else if (!strcmp(argv[0], "K")) {
    String msg;
    if (argc < 2 || strlen(argv[1]) != 1) {
      g_errs++;
      reply("ERR ARGS");
    } else if (g_kick(argv[1][0], msg)) {
      reply("OK KICK");
    } else {
      g_errs++;
      reply(safety::locked() ? lockErr() : "ERR " + msg);
    }
  } else if (!strcmp(argv[0], "T")) {
    int part = argc >= 2 ? atoi(argv[1]) : 0;
    if (part < 0 || part > 2) {
      g_errs++;
      reply("ERR ARGS");
    } else {
      reply(telemetry(part));
    }
  } else if (!strcmp(argv[0], "BUSY")) {
    reply(g_busy() ? "OK BUSY" : "OK IDLE");
  } else if (!strcmp(argv[0], "STOP")) {
    reply(walk(0, 0));
  } else if (!strcmp(argv[0], "STATS")) {
    reply(String("STATS lines=") + g_lines + " walks=" + g_walks + " errs=" + g_errs +
          " echo_bad=" + g_echoBad + " overflow=" + g_overflow);
  } else {
    g_errs++;
    reply("ERR UNKNOWN");
  }
}

struct LineBuf {
  char buf[96];
  size_t len = 0;
  bool feed(uint8_t ch) {
    if (ch == '\r') return false;
    if (ch != '\n') {
      if (len < sizeof(buf) - 1) buf[len++] = (char)ch;
      else g_overflow++;
      return false;
    }
    if (len == 0) return false;
    buf[len] = 0;
    len = 0;
    return true;
  }
} g_rx;

}  // namespace

void begin(WalkFn walkFn, KickFn kickFn, BusyFn busyFn) {
  g_walk = walkFn;
  g_kick = kickFn;
  g_busy = busyFn;
  uart_config_t cfg = {};
  cfg.baud_rate = BAUD;
  cfg.data_bits = UART_DATA_8_BITS;
  cfg.parity = UART_PARITY_DISABLE;
  cfg.stop_bits = UART_STOP_BITS_1;
  cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  cfg.source_clk = UART_SCLK_APB;
  g_installed = uart_driver_install(PORT, 1024, 0, 0, nullptr, 0) == ESP_OK &&
                uart_param_config(PORT, &cfg) == ESP_OK;
  if (!g_installed) {
    Serial.println("[PYNQ] UART1 初始化失敗，通道關閉");
    return;
  }
  Serial.println("[PYNQ] 指令通道開啟（GPIO1）：之後 USB 看不到韌體輸出，打 link off 可以恢復");
  setEnabled(true);
}

void setEnabled(bool on) {
  if (!g_installed || on == g_on) return;
  g_on = on;
  g_rx.len = 0;
  if (on) attach();
  else detach();
}

bool enabled() { return g_on; }

void update() {
  if (!g_installed) return;
  uint8_t ch;
  if (!g_on) {
    // 關閉時 UART0 的輸出也會從 GPIO1 被 UART1 聽到（輸入還接著），丟掉
    while (uart_read_bytes(PORT, &ch, 1, 0) == 1) {}
    return;
  }
  while (uart_read_bytes(PORT, &ch, 1, 0) == 1)
    if (g_rx.feed(ch)) handle(g_rx.buf);
}

void print() {
  Serial.printf("PYNQ 通道：%s，lines=%u walks=%u errs=%u echo_bad=%u overflow=%u\n", g_on ? "開" : "關",
                (unsigned)g_lines, (unsigned)g_walks, (unsigned)g_errs, (unsigned)g_echoBad,
                (unsigned)g_overflow);
}

}  // namespace pynq
