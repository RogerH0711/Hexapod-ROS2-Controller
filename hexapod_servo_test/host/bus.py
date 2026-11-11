"""透過 USB 序列埠對 hexapod_servo_test 韌體下文字指令並印出回覆；check 結果可記到 CSV。

用法（用 PlatformIO 內建的 Python，已附 pyserial）：
  python bus.py "scan 1 3" "info 1"
  python bus.py --log --note "新到第 3 顆" "check 4"
  python bus.py --port COM5 "help"
  python bus.py --repeat 10 --interval 60 "scan 1 12"   # 每分鐘讀一次，共 10 次
  python bus.py "move 1 750 3000" "wait 3.3" "info 1"   # wait <秒> 在主機端等，不送給韌體

開 port 前把 DTR/RTS 設成不拉，避免 HAT 的自動下載電路把 ESP32 重開。
VS Code 的 Serial Monitor 開著時 port 會被占用，要先關掉。
"""
import argparse
import csv
import datetime
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports

WCH_VID = 0x1A86  # HAT 上的 CH343P
CSV_PATH = Path(__file__).resolve().parents[2] / "calibration" / "servos.csv"
CSV_FIELDS = ["time", "id", "result", "fail", "mode", "offset", "lim", "vlim", "tmax",
              "vin", "temp", "err250", "err500", "err750", "note"]


def find_port():
    ports = [p.device for p in list_ports.comports() if p.vid == WCH_VID]
    if len(ports) == 1:
        return ports[0]
    if not ports:
        sys.exit("找不到 CH343 序列埠：ESP32-USB 有插嗎？（或用 --port 指定）")
    sys.exit(f"找到多個 CH343 序列埠 {', '.join(ports)}：先拔掉 Bus Servo 那個 Type-C，或用 --port 指定")


def open_port(name):
    ser = serial.Serial()
    ser.port = name
    ser.baudrate = 115200
    ser.timeout = 0.05
    ser.dtr = False  # 要在 open 之前設，才不會觸發 EN/IO0
    ser.rts = False
    try:
        ser.open()
    except serial.SerialException as e:
        sys.exit(f"開不了 {name}：{e}\n（Serial Monitor 是不是還開著？）")
    return ser


def read_until_prompt(ser, timeout):
    """讀到韌體的提示字元 "> " 為止。回傳 (文字, 是否等到提示字元)。"""
    buf = b""
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        buf += ser.read(256)
        # 沒有輸出的指令（例如 stop）只會回 "> "
        if buf == b"> " or buf.endswith(b"\n> "):
            return buf[:-2].decode("utf-8", errors="replace").replace("\r", ""), True
    return buf.decode("utf-8", errors="replace").replace("\r", ""), False


def parse_check(text):
    rows = []
    for line in text.splitlines():
        if line.startswith("CHECK "):
            rows.append(dict(kv.split("=", 1) for kv in line.split()[1:] if "=" in kv))
    return rows


def append_csv(rows, note):
    CSV_PATH.parent.mkdir(exist_ok=True)
    if not CSV_PATH.exists():
        with open(CSV_PATH, "w", newline="", encoding="utf-8-sig") as f:  # BOM 讓 Excel 正確顯示中文
            csv.writer(f).writerow(CSV_FIELDS)
    now = datetime.datetime.now().isoformat(timespec="seconds")
    with open(CSV_PATH, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS, extrasaction="ignore")
        for r in rows:
            w.writerow({**r, "time": now, "note": note})


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")  # sys.exit 的錯誤訊息走 stderr
    ap =argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("commands", nargs="+", help="依序送出的指令，例如 \"scan 1 3\"")
    ap.add_argument("--port", help="序列埠，例如 COM5（預設自動找 CH343）")
    ap.add_argument("--timeout", type=float, default=20, help="每個指令等回覆的秒數")
    ap.add_argument("--log", action="store_true", help=f"把 check 結果附加到 {CSV_PATH}")
    ap.add_argument("--note", default="", help="寫進 CSV 的備註")
    ap.add_argument("--repeat", type=int, default=1, help="整組指令重複幾次")
    ap.add_argument("--interval", type=float, default=0, help="每次重複之間的秒數")
    args = ap.parse_args()

    ser = open_port(args.port or find_port())
    ok = True
    with ser:
        # 萬一 ESP32 剛開機，等開機訊息印完再送指令
        time.sleep(0.3)
        boot = ser.read(4096)  # 測試韌體或主韌體 hexapod_fw 都適用
        if boot and not boot.endswith(b"> "):
            read_until_prompt(ser, 3)
        for i in range(args.repeat):
            if i:
                time.sleep(args.interval)
            if args.repeat > 1:
                print(f"=== 第 {i + 1}/{args.repeat} 次 {datetime.datetime.now():%H:%M:%S} ===", flush=True)
            for cmd in args.commands:
                # 主機端指令，不送給韌體：等 move 轉完再送下一個
                if cmd.split()[0] == "wait":
                    time.sleep(float(cmd.split()[1]))
                    continue
                # 主韌體的背景監控會主動印警告，清掉前先印出來
                if pending := ser.read(ser.in_waiting or 1).decode("utf-8", errors="replace").strip():
                    print(f"(背景訊息) {pending}")
                ser.reset_input_buffer()
                ser.write((cmd + "\n").encode())
                text, got_prompt = read_until_prompt(ser, args.timeout)
                print(f"> {cmd}")
                if text.strip():
                    print(text.rstrip())
                if not got_prompt:
                    print(f"(等 {args.timeout:g} 秒沒等到提示字元，韌體可能沒在跑或還在執行)")
                    ok = False
                if args.log and (rows := parse_check(text)):
                    append_csv(rows, args.note)
                    print(f"(已記錄 {len(rows)} 筆到 {CSV_PATH})")
                sys.stdout.flush()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
