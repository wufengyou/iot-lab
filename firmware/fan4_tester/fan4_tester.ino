// fan4_tester：5 V 四線（PWM＋測速）筆電風扇測試台。面板在 docs/fan4/index.html（Chrome Web Serial；repo 根目錄執行 serve.cmd，開 http://127.0.0.1:8765/fan4/）。
//
// 板子：Arduino Uno（arduino:avr:uno），序列埠 115200，一行一個指令。
// 接線（units/FAN-PWM-TACH.md 有說明）：
//   風扇 +5 V → Uno 5V        （風扇標籤電流 ≤ 0.4 A 才可以；USB 供電上限 0.5 A，Uno 自己還要吃一點）
//               超過 0.4 A（例如 3 W ÷ 5 V = 0.6 A）→ 改接外部 5 V 電源，**電源 − 一定要接 Uno GND（共地）**
//   風扇 GND  → Uno GND
//   風扇 PWM  → 1 kΩ → Uno D9 （串電阻是保險：萬一接錯線，限流 5 mA，Uno 腳不會燒；
//                               可省略或用 220～470 Ω，但不要 > 1 kΩ：會和風扇內部上拉分壓，「低」不夠低）
//   風扇 FG   → Uno D2        （測速，開集極輸出，用 Uno 內部上拉；面板可關掉上拉做比較）
//   接線辨識時：兩條不確定的線分別接 D2、D3，D9 不接。
//
// 四線風扇的規格值（Intel 4-Wire PWM Fan 規範 rev 1.3 的數字；這顆風扇未實測）：
//   PWM 頻率 25 kHz（容許 21～28 kHz）、風扇內部把 PWM 線上拉、PWM 線斷了＝全速；
//   FG 每圈 2 個脈衝、開集極（風扇只會把線拉低，高電位要靠主機這邊上拉）。
//
// 指令：
//   ?          狀態 → S duty=.. out=.. f=.. ppr=.. pu=.. fl=.. st=.. rpm=.. hz=.. rej=.. pin=..
//   d <0～100> PWM 佔空比（%），可帶一位小數；第一次下這個指令 D9 才開始輸出
//   free       放開 D9（高阻抗）→ 風扇靠自己的上拉＝全速（示範「斷線保護」）
//   f <31～50000> PWM 頻率（Hz）
//   ppr <1～4> 每圈脈衝數
//   pu <0|1>   D2／D3 內部上拉開關
//   fl <µs>    雜訊濾波：電位要連續維持這麼久才算真的變了（0＝不濾，直接數 D2 的每個下降緣）
//   st <ms>    每隔幾 ms 主動送一行 R（0＝不送）；R t=.. rpm=.. d=.. rej=..
//   id         接線辨識：D9 放開，分「上拉關」「上拉開」兩段各 500 ms 量 D2、D3 → ID ...
//   回覆：ok ... ／ err ...
//
// ❌ 2026-11-16 第一版的濾波是「離上一個被接受的下降緣不到 1 ms 就丟掉」。實測（藍黃黑紅四線風扇、全速）：
//    id 在 0.5 s 內，D2（藍）數到 15473～16340 個下降緣、高電位 99～100 %；D3（黃，FG）17034～17702 個、高電位約 70 %
//    → 兩條線都疊著約 31～35 kHz 的窄尖刺。❌ 當時推論來源是風扇內部驅動晶片 —— 錯：真正原因是風扇電源沒和 Uno 共地，
//    接上共地線後雜訊歸零（原始下降緣＝濾波後）。濾波仍保留，用來擋偶發尖刺。
//    尖刺這麼密時，過了 1 ms 馬上又有一根被接受 → rpm 會讀成約 3 萬的假值。
//    改成下面的「取樣＋連續確認」：Timer2 每 100 µs 看一次腳位，新電位要連續 n 次才算數。
//    < 1 µs 的尖刺幾乎取樣不到，取到也撐不過連續 n 次；真的測速脈衝低電位至少 2.5 ms（6000 rpm、PPR 2、50 %）。

const uint8_t PIN_FG = 2;    // INT0（原始邊緣計數）＋ Timer2 取樣（濾波後）
const uint8_t PIN_ID = 3;    // INT1，只在接線辨識時用
// 接線辨識一段量測的結果。放在最上面：Arduino 會把函式原型插在第一個函式前，struct 寫在後面就會「未宣告」（11-16 踩過）
struct Phase { uint16_t raw2, raw3, f2, f3; uint8_t h2, h3; };

const uint8_t PIN_PWM = 9;   // Timer1 OC1A：Uno 上能用硬體產生 25 kHz、又有足夠解析度的腳只有 D9／D10

// ---------- PWM（Timer1，fast PWM mode 14，TOP＝ICR1） ----------
// 25 kHz：16 MHz ÷ 25 kHz ＝ 640 個時脈一週期 → ICR1＝639，佔空比有 640 級（約 0.16 %／級）。
// analogWrite() 在 D9 只有 490 Hz：落在人耳範圍，馬達線圈會「嗡」，而且不符規範 —— 所以自己設 Timer1。
uint32_t pwmHz = 25000;
uint16_t pwmTop = 639;
uint8_t  pwmPresc = 1;
float    dutyPct = 0;
bool     outOn = false;      // false＝D9 高阻抗（開機預設）

// 為什麼開機不輸出：新手接線辨識時可能把不明的線（甚至 +5 V）接到 D9，此時 D9 若輸出 LOW 就是短路。
// 高阻抗最安全；代價是風扇一上電就全速（規範：PWM 線浮空＝全速），手冊有寫。
void pwmApply() {
  if (!outOn) {
    TCCR1A = 0; TCCR1B = 0;
    pinMode(PIN_PWM, INPUT);
    return;
  }
  pinMode(PIN_PWM, OUTPUT);
  uint32_t top = F_CPU / pwmHz - 1; pwmPresc = 1;
  if (top > 65535UL) { top = F_CPU / 8 / pwmHz - 1; pwmPresc = 8; }   // 低於 245 Hz 改除 8
  pwmTop = (uint16_t)top;
  // 0 % 與 100 % 另外處理：fast PWM 在 OCR1A＝0 時仍會吐一個時脈寬的脈衝、＝TOP 時會少一個時脈
  if (dutyPct <= 0 || dutyPct >= 100) {
    TCCR1A = 0; TCCR1B = 0;
    digitalWrite(PIN_PWM, dutyPct >= 100 ? HIGH : LOW);
    return;
  }
  // ❌ 11-16 第一版：先寫 TCCR1A（WGM11 → 已是 PWM 模式）再寫 OCR1A。PWM 模式下 OCR1A 是雙緩衝，
  //    寫進去的值卡在緩衝裡沒生效 → D9 實際送出的是 100 Hz 的極窄尖脈衝（佔空比 ≈ 0）。
  //    D9 跳線到 D2 實測：每秒 10000 次取樣全部讀到低電位，但 INT0 仍數到 100 Hz 下降緣（fl 0 看起來「正確」3000 rpm）。
  //    【推】雙緩衝沒轉進去的確切時機沒查；改成計時器停在一般模式（不緩衝、直接寫入）時寫好所有暫存器，最後才切 PWM 模式並啟動。
  TCCR1A = 0; TCCR1B = 0;
  ICR1 = pwmTop;
  OCR1A = (uint16_t)((pwmTop + 1UL) * dutyPct / 100.0 + 0.5);
  TCNT1 = 0;
  TCCR1A = _BV(COM1A1) | _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | (pwmPresc == 1 ? _BV(CS10) : _BV(CS11));
}

// ---------- 測速 ----------
// 預設 300 µs（連續 3 次取樣）：比尖刺寬得多、又遠短於真脈衝的 2.5 ms。改成 0 可以看「不濾」有多亂。
uint16_t filterUs = 300;
volatile uint8_t confirmN = 3;   // filterUs ÷ 100，Timer2 ISR 用
uint8_t  ppr = 2;
bool     pullup = true;

volatile uint32_t lastEdgeUs = 0;
volatile uint32_t sumDt = 0;     // 這個取樣窗內有效間隔的總和
volatile uint16_t nDt = 0;       // 有效間隔個數
volatile uint16_t nAcc = 0;      // 這個窗內被接受的下降緣
volatile uint16_t nRaw = 0;      // 這個窗內 D2 的原始下降緣（含雜訊）
volatile bool     seen = false;  // 開機後至少接受過一個邊緣
volatile bool     idMode = false;
volatile uint16_t idRaw2 = 0, idRaw3 = 0, idF2 = 0, idF3 = 0;

void tachEdge(uint32_t now) {
  uint32_t dt = now - lastEdgeUs;
  lastEdgeUs = now; nAcc++;
  // 停了一陣子之後的第一個邊緣：間隔很長、不代表轉速，只當起點
  if (seen && dt < 1000000UL) { sumDt += dt; nDt++; }
  seen = true;
}

// INT0：每個原始下降緣都進來。濾波開著時只計數（給「雜訊」用），關著時直接當測速邊緣。
void onFG() {
  if (idMode) { idRaw2++; return; }
  nRaw++;
  if (filterUs == 0) tachEdge(micros());
}
void onID() { idRaw3++; }

// Timer2 每 100 µs：兩個腳各自的「穩定電位＋連續計數」。新電位連續 confirmN 次才換，換成低就是一個下降緣。
// 用 PIND 直接讀（D2＝PD2、D3＝PD3），digitalRead 在 ISR 裡太慢。
volatile uint8_t stab2 = 1, cnt2 = 0, stab3 = 1, cnt3 = 0;
volatile uint32_t t2ticks = 0;   // 診斷：Timer2 中斷跑了幾次（應該每秒 +10000）
volatile uint32_t fAcc = 0;      // 診斷：濾波路徑確認的下降緣總數（不歸零）
ISR(TIMER2_COMPA_vect) {
  t2ticks++;
  uint8_t pd = PIND;
  uint8_t b2 = (pd >> 2) & 1, b3 = (pd >> 3) & 1;
  uint8_t n = confirmN;
  if (b2 != stab2) {
    if (++cnt2 >= n) {
      stab2 = b2; cnt2 = 0;
      if (!b2) { fAcc++; if (idMode) idF2++; else if (filterUs) tachEdge(micros()); }
    }
  } else cnt2 = 0;
  if (b3 != stab3) {
    if (++cnt3 >= n) { stab3 = b3; cnt3 = 0; if (!b3 && idMode) idF3++; }
  } else cnt3 = 0;
}
void timer2Start() {
  // CTC、除 8 → 2 MHz，OCR2A＝199 → 10 kHz。Timer2 沒被別的東西用（Timer0＝millis、Timer1＝PWM）。
  TCCR2A = _BV(WGM21); TCCR2B = _BV(CS21); OCR2A = 199; TCNT2 = 0; TIMSK2 = _BV(OCIE2A);
}

float rpm = 0, hz = 0;
uint16_t rejWin = 0;             // 原始下降緣 − 被接受的 ＝ 被濾掉的雜訊

// 兩種算法：窗內有邊緣 → 平均間隔（解析度好）；窗內沒邊緣 → 依「距離上個邊緣多久」給上限，
// 讓停下來時數字平順往下掉，而不是一直停在最後一個值。超過 1.5 s 沒邊緣就算停。
void sampleRpm() {
  noInterrupts();
  uint32_t s = sumDt; uint16_t n = nDt, acc = nAcc, raw = nRaw; uint32_t le = lastEdgeUs; bool sn = seen;
  sumDt = 0; nDt = 0; nAcc = 0; nRaw = 0;
  interrupts();
  rejWin = raw > acc ? raw - acc : 0;
  if (n > 0) {
    hz = n * 1e6 / (float)s;
  } else {
    uint32_t since = micros() - le;
    if (!sn || since > 1500000UL) hz = 0;
    else { float cap = 1e6 / (float)since; if (cap < hz) hz = cap; }
  }
  rpm = hz * 60.0 / ppr;
}

// ---------- 接線辨識 ----------

void measurePhase(bool pu, Phase &p) {
  pinMode(PIN_FG, pu ? INPUT_PULLUP : INPUT);
  pinMode(PIN_ID, pu ? INPUT_PULLUP : INPUT);
  delay(20);                                   // 上拉切換後讓線上電位穩定
  noInterrupts(); idRaw2 = idRaw3 = idF2 = idF3 = 0; stab2 = (PIND >> 2) & 1; stab3 = (PIND >> 3) & 1; cnt2 = cnt3 = 0; interrupts();
  uint16_t hi2 = 0, hi3 = 0, k = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 500) {               // 500 ms：1000 rpm 的風扇也會有 ≥ 16 個脈衝
    hi2 += digitalRead(PIN_FG); hi3 += digitalRead(PIN_ID); k++;
    delayMicroseconds(200);
  }
  noInterrupts(); p.raw2 = idRaw2; p.raw3 = idRaw3; p.f2 = idF2; p.f3 = idF3; interrupts();
  p.h2 = (uint8_t)(100UL * hi2 / k); p.h3 = (uint8_t)(100UL * hi3 / k);
}

void printPhase(const __FlashStringHelper *tag, const Phase &p) {
  Serial.print(tag);
  Serial.print(F(" d2_e=")); Serial.print(p.raw2); Serial.print(F(" d2_f=")); Serial.print(p.f2); Serial.print(F(" d2_h=")); Serial.print(p.h2);
  Serial.print(F(" d3_e=")); Serial.print(p.raw3); Serial.print(F(" d3_f=")); Serial.print(p.f3); Serial.print(F(" d3_h=")); Serial.print(p.h3);
}

void doId() {
  bool keepOut = outOn; outOn = false; pwmApply();     // 辨識時 D9 一律放開
  uint8_t keepN = confirmN; if (confirmN == 0) confirmN = 3;   // fl＝0 時辨識還是要濾，不然全是雜訊
  idMode = true;
  attachInterrupt(digitalPinToInterrupt(PIN_ID), onID, FALLING);
  Phase a, b;
  measurePhase(false, a);
  measurePhase(true, b);
  detachInterrupt(digitalPinToInterrupt(PIN_ID));
  idMode = false; confirmN = keepN;
  pinMode(PIN_FG, pullup ? INPUT_PULLUP : INPUT);
  pinMode(PIN_ID, INPUT);
  outOn = keepOut; pwmApply();
  printPhase(F("ID nopu"), a); printPhase(F(" pu"), b); Serial.println();
}

// ---------- 指令 ----------
uint16_t streamMs = 0;

void status() {
  Serial.print(F("S duty=")); Serial.print(dutyPct, 1);
  Serial.print(F(" out=")); Serial.print(outOn ? 1 : 0);
  Serial.print(F(" f=")); Serial.print(pwmHz);
  Serial.print(F(" ppr=")); Serial.print(ppr);
  Serial.print(F(" pu=")); Serial.print(pullup ? 1 : 0);
  Serial.print(F(" fl=")); Serial.print(filterUs);
  Serial.print(F(" st=")); Serial.print(streamMs);
  Serial.print(F(" rpm=")); Serial.print((long)(rpm + 0.5));
  Serial.print(F(" hz=")); Serial.print(hz, 1);
  Serial.print(F(" rej=")); Serial.print(rejWin);
  Serial.print(F(" pin=")); Serial.print(digitalRead(PIN_FG) ? 'H' : 'L');
  noInterrupts(); uint32_t tk = t2ticks, fa = fAcc; uint8_t sb = stab2, cn = cnt2, n = confirmN; interrupts();
  Serial.print(F(" t2=")); Serial.print(tk); Serial.print(F(" fa=")); Serial.print(fa);
  Serial.print(F(" sb=")); Serial.print(sb); Serial.print(F(" cn=")); Serial.print(cn); Serial.print(F(" n=")); Serial.println(n);
}

char line[40]; uint8_t len = 0;

void handle(char *s) {
  char *arg = strchr(s, ' ');
  if (arg) { *arg++ = 0; while (*arg == ' ') arg++; }
  bool has = arg && *arg;
  if (!strcmp(s, "?")) { status(); return; }
  if (!strcmp(s, "d") && has) {
    float v = atof(arg);
    if (v < 0 || v > 100) { Serial.println(F("err d 要 0~100")); return; }
    dutyPct = v; outOn = true; pwmApply();
    Serial.print(F("ok d ")); Serial.println(dutyPct, 1); return;
  }
  if (!strcmp(s, "free")) { outOn = false; pwmApply(); Serial.println(F("ok free")); return; }
  if (!strcmp(s, "f") && has) {
    long v = atol(arg);
    if (v < 31 || v > 50000) { Serial.println(F("err f 要 31~50000")); return; }
    pwmHz = v; pwmApply(); Serial.print(F("ok f ")); Serial.println(pwmHz); return;
  }
  if (!strcmp(s, "ppr") && has) {
    int v = atoi(arg);
    if (v < 1 || v > 4) { Serial.println(F("err ppr 要 1~4")); return; }
    ppr = v; Serial.print(F("ok ppr ")); Serial.println(ppr); return;
  }
  if (!strcmp(s, "pu") && has) {
    pullup = atoi(arg) != 0; pinMode(PIN_FG, pullup ? INPUT_PULLUP : INPUT);
    Serial.print(F("ok pu ")); Serial.println(pullup ? 1 : 0); return;
  }
  if (!strcmp(s, "fl") && has) {
    long v = atol(arg);
    // 上限 2000 µs：真的測速脈衝在 6000 rpm 時低電位只有約 2.5 ms，濾得比這長會把真脈衝也吃掉
    if (v < 0 || v > 2000) { Serial.println(F("err fl 要 0~2000（µs，以 100 為單位）")); return; }
    filterUs = (v + 50) / 100 * 100; confirmN = filterUs / 100;
    Serial.print(F("ok fl ")); Serial.println(filterUs); return;
  }
  if (!strcmp(s, "st") && has) {
    long v = atol(arg);
    if (v != 0 && (v < 50 || v > 5000)) { Serial.println(F("err st 要 0 或 50~5000")); return; }
    streamMs = v; Serial.print(F("ok st ")); Serial.println(streamMs); return;
  }
  if (!strcmp(s, "id")) { Serial.println(F("ok id")); doId(); return; }
  Serial.print(F("err 不認得：")); Serial.println(s);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_FG, INPUT_PULLUP);
  pinMode(PIN_ID, INPUT);
  pwmApply();
  attachInterrupt(digitalPinToInterrupt(PIN_FG), onFG, FALLING);
  timer2Start();
  Serial.println(F("fan4_tester ready"));
}

uint32_t lastSample = 0;

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { line[len] = 0; if (len) handle(line); len = 0; }
    else if (len < sizeof(line) - 1) line[len++] = c;
  }
  uint32_t now = millis();
  // 取樣窗：有串流時跟串流同步（反應時間測試要 100 ms 解析度），沒有時 250 ms
  uint16_t win = streamMs ? streamMs : 250;
  if (now - lastSample >= win) {
    lastSample = now; sampleRpm();
    if (streamMs) {
      Serial.print(F("R t=")); Serial.print(now);
      Serial.print(F(" rpm=")); Serial.print((long)(rpm + 0.5));
      Serial.print(F(" d=")); Serial.print(outOn ? dutyPct : -1, 1);
      Serial.print(F(" rej=")); Serial.println(rejWin);
    }
  }
}
