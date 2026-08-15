"""把一個檔案送進 MicroPython 板子（ESP8266 / ESP32），不需要安裝任何工具。

    python host/mp_put.py COM3 firmware/m1-dht11/main.py

只用 pyserial。不需要 ampy、rshell 或 mpremote。


為什麼需要它
============

要讓板子開機就自動吐資料，程式必須存成板上的 ``main.py``。
直接把程式貼進 REPL 只會執行一次，關掉終端機就沒了。

而且序列埠**一次只能被一個程式佔用** —— 你不可能一邊用終端機貼程式、
一邊讓瀏覽器讀資料。所以流程一定是：先寫檔、重開、關掉這支工具、
再讓瀏覽器接手。


怎麼運作
========

用 MicroPython 的 raw REPL（Ctrl-A）。那是專門給工具用的模式：
送進去的程式不會被回顯、執行完會回傳明確的結束標記，
所以可以可靠地判斷成功或失敗 —— 一般 REPL 的回顯解析起來很脆弱。

檔案內容以 ``repr()`` 分塊送出，避免任何跳脫字元、換行或非 ASCII
在傳輸途中被誤解。


用法
====

    python host/mp_put.py <PORT> <本機檔案> [板上檔名]

    python host/mp_put.py COM3 firmware/m1-dht11/main.py
    python host/mp_put.py COM3 mylib.py lib/mylib.py
    python host/mp_put.py COM3 --list          # 列出板上的檔案
    python host/mp_put.py COM3 --no-reset      # 寫完不重開

寫完預設會軟重開（Ctrl-D），讓新的 ``main.py`` 立刻生效。
**接著要關掉這支工具，序列埠才會釋放給下一個程式用。**
"""

from __future__ import annotations

import argparse
import sys
import time

import serial

CTRL_A = b"\x01"   # 進入 raw REPL
CTRL_B = b"\x02"   # 回到一般 REPL
CTRL_C = b"\x03"   # 中斷執行中的程式
CTRL_D = b"\x04"   # raw REPL 裡代表「送出並執行」；一般 REPL 裡是軟重開

CHUNK = 128        # 每次寫入的字元數，太大會塞爆板子的輸入緩衝區


class RawRepl:
    def __init__(self, port: str, baud: int = 115200, timeout: float = 3.0):
        self.s = serial.Serial()
        self.s.port = port
        self.s.baudrate = baud
        self.s.timeout = timeout
        # 不要動 DTR/RTS：某些底座把它們接到 RST/GPIO0，
        # 開埠時亂動會把板子重置或推進下載模式。
        self.s.dtr = False
        self.s.rts = False

    def __enter__(self):
        self.s.open()
        self.s.dtr = False
        self.s.rts = False
        time.sleep(0.2)
        self._enter_raw()
        return self

    def __exit__(self, *exc):
        try:
            self.s.write(CTRL_B)   # 回到一般 REPL，讓人接手時是熟悉的介面
            self.s.flush()
        except Exception:
            pass
        self.s.close()

    def _read_until(self, marker: bytes, timeout: float = 5.0) -> bytes:
        end = time.time() + timeout
        buf = b""
        while time.time() < end:
            buf += self.s.read(256)
            if marker in buf:
                return buf
        raise TimeoutError(f"等不到 {marker!r}；目前收到 {buf[-120:]!r}")

    def _enter_raw(self) -> None:
        self.s.write(CTRL_C)       # 兩次 Ctrl-C 中斷任何正在跑的 main.py
        self.s.write(CTRL_C)
        time.sleep(0.15)
        self.s.reset_input_buffer()
        self.s.write(CTRL_A)
        self._read_until(b"raw REPL; CTRL-B to exit\r\n>")

    def run(self, code: str, timeout: float = 10.0) -> str:
        """在板子上執行一段程式，回傳它的標準輸出。

        ``timeout`` 是等待板子執行完的秒數。跑迴圈或長時間取樣時要加大 ——
        預設的 10 秒對「寫檔」夠用，對「監看 20 秒」就不夠，
        而失敗訊息（等不到結束標記）看起來會很像通訊出問題。
        """
        self.s.write(code.encode("utf-8"))
        self.s.write(CTRL_D)
        self.s.flush()
        # raw REPL 的回應格式： OK <stdout> \x04 <stderr> \x04 >
        resp = self._read_until(b"\x04>", timeout=timeout)
        if not resp.startswith(b"OK"):
            raise RuntimeError(f"板子沒有接受這段程式：{resp[:120]!r}")
        body = resp[2:-2]
        out, _, err = body.partition(b"\x04")
        err = err.strip()
        if err:
            raise RuntimeError(err.decode("utf-8", "replace"))
        return out.decode("utf-8", "replace")

    def soft_reset(self) -> None:
        self.s.write(CTRL_B)
        time.sleep(0.1)
        self.s.write(CTRL_D)
        self.s.flush()


def put(repl: RawRepl, text: str, dest: str) -> None:
    parent = dest.rsplit("/", 1)[0] if "/" in dest else ""
    if parent:
        # 目錄可能已存在，OSError 是正常的
        repl.run(f"import os\ntry:\n os.mkdir({parent!r})\nexcept OSError:\n pass")

    repl.run(f"f=open({dest!r},'w')")
    for i in range(0, len(text), CHUNK):
        repl.run(f"f.write({text[i:i + CHUNK]!r})")
    repl.run("f.close()")

    size = repl.run(f"import os\nprint(os.stat({dest!r})[6])").strip()
    print(f"寫入 {dest}：本機 {len(text)} 字元 -> 板上 {size} bytes")
    if size.isdigit() and int(size) != len(text.encode("utf-8")):
        print("  ⚠ 大小不符，請重試", file=sys.stderr)


def main() -> int:
    ap = argparse.ArgumentParser(
        description="把檔案送進 MicroPython 板子（只需 pyserial）")
    ap.add_argument("port", help="序列埠，例如 COM3")
    ap.add_argument("source", nargs="?", help="要送的本機檔案")
    ap.add_argument("dest", nargs="?", help="板上檔名（預設同來源檔名）")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--list", action="store_true", help="只列出板上的檔案")
    ap.add_argument("--no-reset", action="store_true", help="寫完不軟重開")
    args = ap.parse_args()

    try:
        with RawRepl(args.port, args.baud) as repl:
            if args.list:
                print(repl.run("import os\nprint(os.listdir())").strip())
                return 0

            if not args.source:
                ap.error("要送檔案的話，source 是必填的")

            text = open(args.source, encoding="utf-8").read()
            dest = args.dest or args.source.replace("\\", "/").rsplit("/", 1)[-1]
            put(repl, text, dest)
            print("板上檔案：", repl.run("import os\nprint(os.listdir())").strip())

            if not args.no_reset:
                repl.soft_reset()
                print("已軟重開，新的 main.py 生效中")
    except serial.SerialException as e:
        print(f"開不了 {args.port}：{e}", file=sys.stderr)
        print("（序列埠一次只能被一個程式佔用——先關掉終端機或瀏覽器分頁）",
              file=sys.stderr)
        return 1
    except (TimeoutError, RuntimeError) as e:
        print(f"失敗：{e}", file=sys.stderr)
        print("（板子上跑的是 MicroPython 嗎？鮑率對嗎？）", file=sys.stderr)
        return 1

    print("\n序列埠已釋放，現在可以打開瀏覽器的即時檢視器了。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
