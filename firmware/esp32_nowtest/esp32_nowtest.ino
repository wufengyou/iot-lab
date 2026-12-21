// 單元：units/ESP32S3-ESPNOW-LINK.md　網頁：docs/espnow/（Chrome/Edge 開，Web Serial）
// 板子：任何 ESP32 系列都可以（單元裡用 ESP32-S3-DevKitC-1 N16R8）。在 Arduino 核心 esp32:esp32 4.0.0 編譯並實機跑過；
// 較舊的 3.x 核心 onSent() 的參數格式不同（第一個參數是 const uint8_t *mac），要改那一行；1470 B 長封包要 IDF 5.4 以上。
// N16R8 的編譯選項：FlashSize=16M、PSRAM=opi（八線 PSRAM，選錯會讀不到或一直重開）。這支程式本身用不到 PSRAM。
// 每一片都燒同一支；誰送誰收由序列埠指令決定。
//
// ESP-NOW 連線測試（麥克風、功放還沒到貨時先量「無線這一段」）。
//
// 為什麼這樣測：對講機的無線需求是「固定速率、持續地送小封包」，不是一次傳大檔。
// 所以用正弦波假裝語音，照真實語音的速率廣播，看接收端每秒：
//   收到幾包、掉幾包（看序號缺口）、內容有沒有壞（checksum）、RSSI、最大封包間隔（抖動）。
// 最大間隔決定之後抖動緩衝要多深；掉包率決定要不要做補包或降碼率。
//
// 語音速率換算：8 kHz × 16 bit 單聲道 = 16000 B/s
//   → `tx 64 250`（每秒 64 包 × 250 B）≈ 真實語音；`tx 32 500` 是同樣碼率、包大一點。
//   16 kHz 就是兩倍：`tx 128 250`。
// 來回延遲：`ping 1` 每 200 ms 廣播 PING，對方回 PONG（也是廣播，內容帶目標 MAC，別人忽略）。
//
// 序列埠指令（115200，換行結尾）：
//   tx <每秒包數> [位元組]   開始廣播假語音；tx 0 停止。位元組上限 1470（ESP-NOW v2）
//   ping 1 | ping 0          開／關來回延遲量測
//   ch <1-13>                換頻道（所有板子要同頻道）
//   id                       印 MAC、頻道
//   b                        RGB 燈閃 3 下（找實體板子）
//   fwd <MAC> <指令>         經 ESP-NOW 把指令轉給那一片（遠端板子沒接電腦時用）
//   rpt 1 | rpt 0            開／關無線回報（預設開）
//
// 無線回報（12-21 加，為了距離測試）：每片每秒把自己印出的報告行也打包廣播一次（T_REPORT）。
// 插在電腦上的板子收到後印 `via <MAC> #<序號> rssi=<dBm> | <原文>`，網頁把它當成那片的輸出。
// 轉印出來的行「不」再回報（不然兩片會互相轉來轉去）。rssi 是「遠端 → 這片」方向的訊號。
// 代價：每片每秒多 1 包，對 ⑥ 全部一起講 有一點影響；要乾淨對照時 `rpt 0`。
//
// RGB 燈（僅接收端有東西收時）：綠 = 這一秒掉包 < 1%、黃 < 10%、紅 ≥ 10%，一秒沒收到就熄。
// 拿行動電源帶著接收端走，就能不看電腦做距離測試。
//
// 頻道預設 1（2412 MHz）。附近有 nRF24 之類的 2.4 GHz 裝置時，讓兩邊頻率離遠一點（例如 nRF24 用 ch 74～76 ≈ 2474～2476 MHz）。

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_mac.h>
#include <math.h>

static uint8_t channel = 1;
static const uint8_t BCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
static const uint32_t MAGIC = 0x53334E57;  // "WN3S"
enum : uint8_t { T_DATA = 1, T_PING = 2, T_PONG = 3, T_REPORT = 4, T_CMD = 5 };

struct __attribute__((packed)) Hdr {
  uint32_t magic;
  uint8_t type;
  uint8_t target[6];   // PONG 的目標；其他類型不用
  uint8_t pad;
  uint32_t seq;
  uint32_t t_us;       // PING/PONG：送出 PING 的時間（原封退回）
  uint16_t len;        // 整包長度
  uint16_t sum;        // payload 的 16-bit 加總
};

static uint8_t myMac[6];

// ---------- 接收統計（回呼在 Wi-Fi 工作裡跑，用 spinlock 保護） ----------
struct Src {
  uint8_t mac[6];
  bool used;
  uint32_t lastSeq;
  bool haveSeq;
  uint32_t lastArrUs;
  // 這一秒
  uint32_t rx, lost, dup, bad, bytes, maxGapUs;
  int32_t rssiSum;
  int8_t rssiMin, rssiMax;
  // 累計
  uint32_t totRx, totLost;
};
static const int MAXSRC = 8;
static Src srcs[MAXSRC];
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// PONG 待送（收到 PING 時在回呼裡記下，loop 裡送；回呼裡不要呼叫 esp_now_send）
static volatile bool pongPending = false;
static uint8_t pongTarget[6];
static uint32_t pongT, pongSeq;

// 來回延遲統計
static uint32_t rttN = 0, rttSumUs = 0, rttMaxUs = 0, pingSent = 0;

// 無線回報：別片傳來的回報先放進小環形佇列，loop 裡再印（回呼裡不印序列埠）
struct Rpt { uint8_t mac[6]; int8_t rssi; uint32_t seq; uint16_t len; char text[1400]; };
static const int RPTQ = 4;
static Rpt rptQ[RPTQ];
static volatile int rptHead = 0, rptTail = 0;
// 收到的遠端指令（T_CMD 目標是自己）
static volatile bool cmdPending = false;
static char cmdBuf[128];
// 自己要送出的回報內容（out() 累積，每秒送一次）
static bool rptOn = true;
static char myRpt[1400];
static int myRptLen = 0;
static uint32_t myRptSeq = 0;

// 印到序列埠，同時累積進無線回報
static void out(const char *fmt, ...) {
  char tmp[256];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if (n >= (int)sizeof(tmp)) n = sizeof(tmp) - 1;
  Serial.write((const uint8_t *)tmp, n);
  if (rptOn && myRptLen + n < (int)sizeof(myRpt)) {
    memcpy(myRpt + myRptLen, tmp, n);
    myRptLen += n;
  }
}

// 傳送統計
static volatile uint32_t cbOk = 0, cbFail = 0;
static uint32_t txCalls = 0, txErr = 0;

static uint16_t sum16(const uint8_t *p, int n) {
  uint16_t s = 0;
  for (int i = 0; i < n; i++) s += p[i];
  return s;
}

static Src *findSrc(const uint8_t *mac) {
  for (int i = 0; i < MAXSRC; i++)
    if (srcs[i].used && memcmp(srcs[i].mac, mac, 6) == 0) return &srcs[i];
  for (int i = 0; i < MAXSRC; i++)
    if (!srcs[i].used) {
      memset(&srcs[i], 0, sizeof(Src));
      srcs[i].used = true;
      memcpy(srcs[i].mac, mac, 6);
      srcs[i].rssiMin = 127;
      srcs[i].rssiMax = -128;
      return &srcs[i];
    }
  return nullptr;
}

static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len < (int)sizeof(Hdr)) return;
  Hdr h;
  memcpy(&h, data, sizeof(Hdr));
  if (h.magic != MAGIC) return;
  uint32_t now = micros();
  int8_t rssi = info->rx_ctrl ? info->rx_ctrl->rssi : 0;

  if (h.type == T_PING) {
    portENTER_CRITICAL(&mux);
    memcpy(pongTarget, info->src_addr, 6);
    pongT = h.t_us;
    pongSeq = h.seq;
    pongPending = true;
    portEXIT_CRITICAL(&mux);
    return;
  }
  if (h.type == T_PONG) {
    if (memcmp(h.target, myMac, 6) != 0) return;
    uint32_t rtt = now - h.t_us;
    portENTER_CRITICAL(&mux);
    rttN++;
    rttSumUs += rtt;
    if (rtt > rttMaxUs) rttMaxUs = rtt;
    portEXIT_CRITICAL(&mux);
    return;
  }
  if (h.type == T_REPORT) {
    int next = (rptHead + 1) % RPTQ;
    if (next == rptTail) return;  // 佇列滿就丟（loop 沒跟上）
    Rpt &r = rptQ[rptHead];
    memcpy(r.mac, info->src_addr, 6);
    r.rssi = rssi;
    r.seq = h.seq;
    r.len = min((int)sizeof(r.text) - 1, len - (int)sizeof(Hdr));
    memcpy(r.text, data + sizeof(Hdr), r.len);
    r.text[r.len] = 0;
    rptHead = next;
    return;
  }
  if (h.type == T_CMD) {
    if (memcmp(h.target, myMac, 6) != 0 || cmdPending) return;
    int n = min((int)sizeof(cmdBuf) - 1, len - (int)sizeof(Hdr));
    memcpy(cmdBuf, data + sizeof(Hdr), n);
    cmdBuf[n] = 0;
    cmdPending = true;
    return;
  }
  if (h.type != T_DATA) return;

  bool ok = (h.len == len) && (sum16(data + sizeof(Hdr), len - sizeof(Hdr)) == h.sum);
  portENTER_CRITICAL(&mux);
  Src *s = findSrc(info->src_addr);
  if (s) {
    if (!ok) s->bad++;
    if (s->haveSeq) {
      if (h.seq == s->lastSeq + 1) {
      } else if (h.seq > s->lastSeq + 1 && h.seq - s->lastSeq < 100000) {
        s->lost += h.seq - s->lastSeq - 1;
        s->totLost += h.seq - s->lastSeq - 1;
      } else if (h.seq <= s->lastSeq && s->lastSeq - h.seq < 1000) {
        s->dup++;  // 重複或亂序
      }            // 其他：對方重開機，序號從頭來 → 不算掉包
      uint32_t gap = now - s->lastArrUs;
      if (gap > s->maxGapUs) s->maxGapUs = gap;
    }
    if (!s->haveSeq || h.seq > s->lastSeq || s->lastSeq - h.seq >= 1000) s->lastSeq = h.seq;
    s->haveSeq = true;
    s->lastArrUs = now;
    s->rx++;
    s->totRx++;
    s->bytes += len;
    s->rssiSum += rssi;
    if (rssi < s->rssiMin) s->rssiMin = rssi;
    if (rssi > s->rssiMax) s->rssiMax = rssi;
  }
  portEXIT_CRITICAL(&mux);
}

static void onSent(const esp_now_send_info_t *info, esp_now_send_status_t st) {
  if (st == ESP_NOW_SEND_SUCCESS) cbOk++;
  else cbFail++;
}

// ---------- 傳送 ----------
static uint32_t txRate = 0, txLen = 250, txSeq = 0, nextTxUs = 0;
static bool pingOn = false;
static uint32_t nextPingMs = 0, pingSeq = 0;
static uint8_t buf[1470];
static float phase = 0;

static void sendData() {
  Hdr h = {};
  h.magic = MAGIC;
  h.type = T_DATA;
  h.seq = txSeq++;
  h.t_us = micros();
  h.len = txLen;
  // 假語音：1 kHz 正弦、8 kHz 取樣、16-bit，相位跨包連續
  int16_t *smp = (int16_t *)(buf + sizeof(Hdr));
  int n = (txLen - sizeof(Hdr)) / 2;
  for (int i = 0; i < n; i++) {
    smp[i] = (int16_t)(12000 * sinf(phase));
    phase += 2 * M_PI * 1000 / 8000;
    if (phase > 2 * M_PI) phase -= 2 * M_PI;
  }
  if ((txLen - sizeof(Hdr)) & 1) buf[txLen - 1] = 0x55;
  h.sum = sum16(buf + sizeof(Hdr), txLen - sizeof(Hdr));
  memcpy(buf, &h, sizeof(Hdr));
  txCalls++;
  if (esp_now_send(BCAST, buf, txLen) != ESP_OK) txErr++;
}

static void sendCtl(uint8_t type, const uint8_t *target, uint32_t seq, uint32_t t) {
  Hdr h = {};
  h.magic = MAGIC;
  h.type = type;
  if (target) memcpy(h.target, target, 6);
  h.seq = seq;
  h.t_us = t;
  h.len = sizeof(Hdr);
  esp_now_send(BCAST, (uint8_t *)&h, sizeof(Hdr));
}

// ---------- 其他 ----------
static void led(uint8_t r, uint8_t g, uint8_t b) {
#ifdef RGB_BUILTIN
  rgbLedWrite(RGB_BUILTIN, r, g, b);
#endif
}

static void printId() {
  out("id mac=%02x:%02x:%02x:%02x:%02x:%02x ch=%u\n", myMac[0], myMac[1], myMac[2],
                myMac[3], myMac[4], myMac[5], channel);
}

static void setChannel(uint8_t ch) {
  channel = ch;
  esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
  printId();
}

static String line;

static void handleCmd(String c) {
  c.trim();
  if (c.startsWith("tx")) {
    int a = 0, b = 0;
    int k = sscanf(c.c_str(), "tx %d %d", &a, &b);
    txRate = (k >= 1 && a > 0) ? a : 0;
    if (k >= 2) txLen = constrain(b, (int)sizeof(Hdr), 1470);
    nextTxUs = micros();
    cbOk = cbFail = 0;
    txCalls = txErr = 0;
    out("tx rate=%lu len=%lu (%lu B/s)\n", (unsigned long)txRate, (unsigned long)txLen,
                  (unsigned long)(txRate * txLen));
  } else if (c.startsWith("ping")) {
    pingOn = c.endsWith("1");
    rttN = rttSumUs = rttMaxUs = pingSent = 0;
    out("ping %s\n", pingOn ? "on" : "off");
  } else if (c.startsWith("fwd ")) {
    // fwd <MAC> <指令>（MAC 寫完整 6 段，冒號分隔）
    unsigned m[6];
    if (sscanf(c.c_str(), "fwd %x:%x:%x:%x:%x:%x", &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) == 6 && c.length() > 22) {
      String sub = c.substring(22);
      sub.trim();
      uint8_t pkt[sizeof(Hdr) + 120];
      Hdr h = {};
      h.magic = MAGIC;
      h.type = T_CMD;
      for (int i = 0; i < 6; i++) h.target[i] = m[i];
      int n = min((int)sub.length(), 120);
      h.len = sizeof(Hdr) + n;
      memcpy(pkt, &h, sizeof(Hdr));
      memcpy(pkt + sizeof(Hdr), sub.c_str(), n);
      // 廣播沒有重送 → 同一個指令連送 3 次，對方收到重複的也沒關係（指令都是「設定成某值」）
      for (int k = 0; k < 3; k++) { esp_now_send(BCAST, pkt, h.len); delay(5); }
      Serial.printf("fwd -> %02x:%02x '%s'\n", m[4], m[5], sub.c_str());
    } else Serial.println("fwd usage: fwd <MAC 6 bytes, colon separated> <cmd>");
  } else if (c.startsWith("rpt")) {
    rptOn = c.endsWith("1");
    myRptLen = 0;
    Serial.printf("rpt %s\n", rptOn ? "on" : "off");
  } else if (c.startsWith("ch")) {
    int ch = c.substring(2).toInt();
    if (ch >= 1 && ch <= 13) setChannel(ch);
  } else if (c == "id") {
    printId();
  } else if (c == "b") {
    for (int i = 0; i < 3; i++) { led(0, 0, 64); delay(200); led(0, 0, 0); delay(200); }
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleep(false);  // 省電模式會讓接收端週期性睡著 → 掉包，對講機一定要關
  esp_read_mac(myMac, ESP_MAC_WIFI_STA);
  esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    Serial.println("esp_now_init FAIL");
    return;
  }
  uint32_t ver = 0;
  esp_now_get_version(&ver);
  esp_now_register_recv_cb(onRecv);
  esp_now_register_send_cb(onSent);
  esp_now_peer_info_t p = {};
  memcpy(p.peer_addr, BCAST, 6);
  p.channel = 0;  // 0 = 跟著目前頻道
  p.ifidx = WIFI_IF_STA;
  p.encrypt = false;
  esp_now_add_peer(&p);
  Serial.printf("\n=== nowtest  espnow v%lu ===\n", (unsigned long)ver);
  printId();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (line.length()) handleCmd(line);
      line = "";
    } else line += c;
  }

  if (txRate) {
    uint32_t iv = 1000000UL / txRate;
    int guard = 0;
    while ((int32_t)(micros() - nextTxUs) >= 0 && guard++ < 4) {
      sendData();
      nextTxUs += iv;
    }
    if ((int32_t)(micros() - nextTxUs) > 200000) nextTxUs = micros();  // 落後太多就不追
  }

  // 別片的無線回報 → 轉印到序列埠（不經 out()，不會再被回報出去）
  while (rptTail != rptHead) {
    Rpt &r = rptQ[rptTail];
    char *p = r.text;
    while (*p) {
      char *nl = strchr(p, '\n');
      if (nl) *nl = 0;
      if (*p) Serial.printf("via %02x:%02x:%02x:%02x:%02x:%02x #%lu rssi=%d | %s\n", r.mac[0], r.mac[1], r.mac[2],
                            r.mac[3], r.mac[4], r.mac[5], (unsigned long)r.seq, r.rssi, p);
      if (!nl) break;
      p = nl + 1;
    }
    rptTail = (rptTail + 1) % RPTQ;
  }

  // 遠端指令（fwd 轉來的）
  if (cmdPending) {
    String c = String(cmdBuf);
    handleCmd(c);
    cmdPending = false;  // 執行完才清：執行期間到達的重複指令（fwd 會連送 3 次）直接丟掉
  }

  if (pongPending) {
    uint8_t t[6];
    uint32_t tt, sq;
    portENTER_CRITICAL(&mux);
    memcpy(t, pongTarget, 6);
    tt = pongT;
    sq = pongSeq;
    pongPending = false;
    portEXIT_CRITICAL(&mux);
    sendCtl(T_PONG, t, sq, tt);
  }

  if (pingOn && (int32_t)(millis() - nextPingMs) >= 0) {
    nextPingMs = millis() + 200;
    sendCtl(T_PING, nullptr, pingSeq++, micros());
    pingSent++;
  }

  static uint32_t lastRep = 0, lastIdle = 0;
  if (millis() - lastRep >= 1000) {
    lastRep = millis();
    Src snap[MAXSRC];
    portENTER_CRITICAL(&mux);
    memcpy(snap, srcs, sizeof(srcs));
    for (int i = 0; i < MAXSRC; i++) {
      Src &s = srcs[i];
      s.rx = s.lost = s.dup = s.bad = s.bytes = s.maxGapUs = 0;
      s.rssiSum = 0;
      s.rssiMin = 127;
      s.rssiMax = -128;
    }
    uint32_t rn = rttN, rs = rttSumUs, rm = rttMaxUs, ps = pingSent;
    rttN = rttSumUs = rttMaxUs = pingSent = 0;
    portEXIT_CRITICAL(&mux);

    bool any = false;
    float worst = 0;
    for (int i = 0; i < MAXSRC; i++) {
      Src &s = snap[i];
      if (!s.used || (s.rx == 0 && s.lost == 0)) continue;
      any = true;
      float lossPct = 100.0f * s.lost / (s.rx + s.lost);
      if (lossPct > worst) worst = lossPct;
      float totPct = s.totRx + s.totLost ? 100.0f * s.totLost / (s.totRx + s.totLost) : 0;
      out("rx %02x:%02x n=%lu lost=%lu (%.1f%%, tot %.2f%%) dup=%lu bad=%lu rssi=%d[%d..%d] gapmax=%.1fms %.1fkB/s\n",
                    s.mac[4], s.mac[5], (unsigned long)s.rx, (unsigned long)s.lost, lossPct, totPct,
                    (unsigned long)s.dup, (unsigned long)s.bad,
                    s.rx ? (int)(s.rssiSum / (int32_t)s.rx) : 0, s.rssiMin, s.rssiMax,
                    s.maxGapUs / 1000.0f, s.bytes / 1000.0f);
    }
    if (txRate) {
      out("tx calls=%lu err=%lu cb_ok=%lu cb_fail=%lu\n", (unsigned long)txCalls,
                    (unsigned long)txErr, (unsigned long)cbOk, (unsigned long)cbFail);
      txCalls = txErr = 0;
      cbOk = cbFail = 0;
    }
    if (pingOn) {
      out("ping sent=%lu pong=%lu rtt_avg=%.2fms rtt_max=%.2fms\n", (unsigned long)ps,
                    (unsigned long)rn, rn ? rs / 1000.0f / rn : 0.0f, rm / 1000.0f);
    }
    if (any) {
      if (worst < 1) led(0, 24, 0);
      else if (worst < 10) led(24, 16, 0);
      else led(32, 0, 0);
    } else {
      led(0, 0, 0);
      if (!txRate && !pingOn && millis() - lastIdle > 10000) {
        lastIdle = millis();
        out("idle\n");
      }
    }
    // 把這一秒印過的報告行打包成一個 T_REPORT 廣播出去
    if (rptOn && myRptLen > 0) {
      Hdr h = {};
      h.magic = MAGIC;
      h.type = T_REPORT;
      h.seq = myRptSeq++;
      h.len = sizeof(Hdr) + myRptLen;
      memcpy(buf, &h, sizeof(Hdr));
      memcpy(buf + sizeof(Hdr), myRpt, myRptLen);
      esp_now_send(BCAST, buf, h.len);
    }
    myRptLen = 0;
  }
}
