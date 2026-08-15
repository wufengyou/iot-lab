"""M1：DHT11 溫濕度 -> JSON Lines -> 序列埠

MicroPython（ESP8266 / ESP32）。存成板上的 main.py，開機就自動跑。

輸出格式（一行一筆）：

    {"dev":"dht11-01","temp_c":27,"rh_pct":63,"seq":12}
    {"dev":"dht11-01","read_err":1,"seq":13}

任何能讀序列埠的東西都吃得下 —— 瀏覽器的即時檢視器、主機端腳本、
或只是一個終端機。


三個刻意的設計
==============

**沒有時間戳。** 板子上沒有 RTC，斷電後它不知道現在幾點。與其送一個
看起來像時間、實際上從 2000 年開始亂數的值，不如不送 —— 讓接收端用
收到的時刻蓋章。檢視器就是這樣處理的。
「時間到底從哪裡來、可不可信」是 M11 的主題。

**讀取失敗會送出一行。** DHT11 的 checksum 偶爾會錯，這是它的正常行為。
失敗時送 ``read_err`` 而不是安靜跳過 —— **失效本身就是資料**，
在圖表上會變成一條可以觀察的曲線。安靜跳過會讓你以為感測器很完美。

**有 seq 流水號。** 有了它才分得出「感測器沒送」與「資料在路上掉了」。
序號跳號代表傳輸有問題，不是感測器的問題。
"""

import time

import dht
import machine

# GPIO14 = D1 mini 上的 D5。
# 刻意避開 GPIO0 / GPIO2 / GPIO15 —— 那三支是開機模式的 strapping 腳，
# 上面掛東西可能導致開機失敗或直接進入下載模式。
# 這是「能用的腳位」與「該用的腳位」的差別。
PIN = 14

DEVICE = "dht11-01"

# DHT11 規格上的最小取樣間隔是 1 秒，實務上建議 2 秒。
# 讀太快只會拿到上一次的快取值，看起來像感測器「卡住」。
PERIOD_MS = 2000

sensor = dht.DHT11(machine.Pin(PIN))
seq = 0

# 開機後給感測器一點時間穩定；太早讀第一筆常常會失敗。
time.sleep_ms(1500)

while True:
    seq += 1
    try:
        sensor.measure()
        # DHT11 只給整數：溫度 1 °C、濕度 1 % 的解析度。
        # 畫成圖會看到明顯的階梯，那就是量化誤差，肉眼可見。
        print('{"dev":"%s","temp_c":%d,"rh_pct":%d,"seq":%d}'
              % (DEVICE, sensor.temperature(), sensor.humidity(), seq))
    except OSError:
        # checksum 錯誤或逾時。送出來，不要藏起來。
        print('{"dev":"%s","read_err":1,"seq":%d}' % (DEVICE, seq))

    time.sleep_ms(PERIOD_MS)
