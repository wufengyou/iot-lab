"""M10a：PIR 人體感測 -> 事件型 JSON Lines -> 序列埠

MicroPython（ESP8266 / ESP32）。存成板上的 main.py，開機就自動跑。

接線（HC-SR501）：

    VCC -> 5V      （不是 3V3。規格 5-20 V）
    OUT -> D6 / GPIO12   （輸出是 3.3 V，不用分壓）
    GND -> G

輸出：

    {"dev":"pir-01","state":1,"seq":7,"warm":0}
    {"dev":"pir-01","state":0,"seq":8,"warm":0,"high_ms":3250}
    {"dev":"pir-01","state":0,"seq":9,"warm":0,"hb":1,"up_s":42}


和 M1 最重要的差別：這是事件，不是取樣
====================================

M1 每 2 秒送一筆，不管有沒有變化。這一課只在**狀態改變時**送 ——
這是完全不同的資料形狀，而它帶來一個新問題：

    **「什麼都沒發生」和「裝置死了」長得一模一樣。**

兩者都是「畫面上沒有新資料」。所以事件型的資料流一定要有**心跳**：
每 5 秒送一筆「我還活著，目前狀態是 X」。有了它，沉默就有了意義 ——
沒有心跳才是真的出事。

這個設計問題在週期取樣的 M1 裡不存在，因為每一筆本身就是心跳。


warm 欄位：暖機期是資料的一部分
==============================

HC-SR501 開機後 30-60 秒內輸出會亂跳。這不是故障，是它的正常行為。

與其在暖機期把資料丟掉（那會讓你看不到它真正的樣子），
不如**標記**起來：``warm=1`` 表示這筆落在暖機期。
你會在圖上親眼看到那段雜訊，然後看到它自己安靜下來。

**「剛接好一直誤觸發」幾乎都是沒等暖機** —— 又一個間歇性其實是條件性的例子。


high_ms：把觸發模式變成可量測的東西
==================================

沒有跳線帽時 H/L 那支腳是浮空的，行為不確定。與其猜，不如量：
每次輸出從 1 掉回 0 時，送出這次持續了幾毫秒。

    持續時間跟著「人待多久」變化      -> 可重複觸發（H）
    持續時間固定成某個值後就掉下來    -> 單次觸發（L），那個值就是延時電位器設定的長度

**設定值不是從跳線位置讀出來的，是從行為量出來的。**
"""

import time

import machine

PIN = 12              # D1 mini 的 D6。避開 GPIO0/2/15 這些開機 strapping 腳
DEVICE = "pir-01"

POLL_MS = 50          # 取樣夠快才不會漏掉短脈衝
HEARTBEAT_MS = 5000   # 沉默時每 5 秒報一次「我還在」
WARMUP_MS = 60000     # HC-SR501 的暖機期，資料照送但標記起來

pir = machine.Pin(PIN, machine.Pin.IN)

seq = 0
last = pir.value()
since_change = time.ticks_ms()
last_hb = time.ticks_ms()
boot = time.ticks_ms()


def emit(state, extra=""):
    global seq
    seq += 1
    warm = 1 if time.ticks_diff(time.ticks_ms(), boot) < WARMUP_MS else 0
    print('{"dev":"%s","state":%d,"seq":%d,"warm":%d%s}'
          % (DEVICE, state, seq, warm, extra))


emit(last)   # 開機先報一次目前狀態，讓圖表有起點

while True:
    now = time.ticks_ms()
    cur = pir.value()

    if cur != last:
        held = time.ticks_diff(now, since_change)
        # 只有「回到 0」才報持續時間 —— 那是這次觸發實際維持了多久
        emit(cur, ',"high_ms":%d' % held if cur == 0 else "")
        last = cur
        since_change = now
        last_hb = now

    elif time.ticks_diff(now, last_hb) >= HEARTBEAT_MS:
        emit(cur, ',"hb":1,"up_s":%d' % (time.ticks_diff(now, boot) // 1000))
        last_hb = now

    time.sleep_ms(POLL_MS)
