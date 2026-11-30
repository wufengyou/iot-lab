// 光碟機主軸 BLDC（三相、無霍爾）開迴路正弦驅動。L298N 或兩片 DRV8833 都能用。
// 單元說明：units/BLDC-OPEN-LOOP.md　操控面板：docs/bldc/index.html（Chrome／Edge，Web Serial）
//
// ── 原理 ─────────────────────────────────────────────────────────────
//   三相各一個半橋，輸出佔空比 = 50 % ± A·sin(θ + 0／120／240°)。三相平均電壓差 120°，
//   在定子上合成旋轉磁場；θ 依設定的電氣頻率前進，轉子被磁場「拖著」轉。
//   開迴路 = 程式不知道轉子在哪 → 加速太快或負載太大會失步（抖、停、嗡嗡叫）。
//
// ── 兩種驅動板 ───────────────────────────────────────────────────────
//   L298N：一支 IN 管一個 OUT（IN 高 → OUT 接電源），一片就有 4 個獨立半橋，用 3 個。
//   DRV8833：每個 H 橋只有 IN1、IN2 兩支輸入，真值表：
//     IN1 IN2 │ OUT1 OUT2
//      0   0  │  Z    Z     滑行（放開）
//      0   1  │  L    H
//      1   0  │  H    L
//      1   1  │  L    L     煞車
//   兩個輸出不會同時是 H，所以不能一個 H 橋當兩相。但只用 OUT1：IN1 固定 1 時，
//   IN2=0 → OUT1=H、IN2=1 → OUT1=L，就是一個獨立半橋。三相要 3 個 H 橋 = 兩片。
//   OUT1 在 IN2 為低時才是高 → PWM 要反相送：IN2 = 255 − d。
//   （不用「IN2=0、PWM 送 IN1」：那樣關閉期是滑行 Z，平均電壓會跟著電流變。）
//
// ── 腳位 ─────────────────────────────────────────────────────────────
//   相 │ PWM 腳 │ L298N    │ DRV8833（IN2，反相）│ DRV8833 IN1 │ 輸出
//   U  │ D9     │ IN1      │ #1 AIN2             │ D4 → #1 AIN1│ L298N OUT1／#1 AO1
//   V  │ D10    │ IN2      │ #1 BIN2             │ D7 → #1 BIN1│ L298N OUT2／#1 BO1
//   W  │ D11    │ IN3      │ #2 AIN2             │ D8 → #2 AIN1│ L298N OUT3／#2 AO1
//   DRV8833 兩片 STBY（晶片 nSLEEP）→ D12。**一定要接**：nSLEEP 內部下拉，沒接就是睡眠、完全沒輸出。
//   為什麼 D9／D10／D11：三支同頻 PWM 又不能動 Timer0（millis／micros）→ Timer1（D9、D10）＋ Timer2（D11）。
//
// ── PWM 頻率（實測，兩種板子方向相反）─────────────────────────────────
//   L298N：31.4 kHz 轉不動（雙極電晶體開關延遲 1～2 µs，吃掉 ±5 % 的佔空差）→ 用 3.92 kHz。
//   DRV8833：31.4 kHz 比 3.92 kHz 好約一倍（同條件失步點約 1000 對 476 rpm）。
//
// ── 電流（兩種板子都沒有限流，靠振幅 A 限）───────────────────────────────
//   低速（反電動勢 ≈ 0）最壞：I峰 ≈ (√3/2 · A · VM) ÷ (R線間 + R開關)
//   R開關：DRV8833 約 0.36 Ω【型錄】；L298N 是約 2 V 的壓降，不是電阻，公式不扣 → 估出來偏高。
//   例：線間 1.2 Ω、DRV8833、9 V：A 0.10 → 0.5 A　0.20 → 1.0 A　0.30 → 1.5 A（每橋上限）。
//   所以 A 從 0.06 起、上限 0.30；大振幅只在高轉速、轉動中才加。
//   ⚠ DRV8833 VM 最高 10.8 V，12 V 會燒。L298N 每路 2 A。
//
// ── 序列埠 115200，一行一個指令 ────────────────────────────────────────
//   go          從 2 Hz 起轉，爬到目標          x      停（DRV8833：放開；L298N：三相接地）
//   brake       三相都接地                      rev    反轉（先停 0.5 秒）
//   hz <v>      目標電氣頻率                    rpm <v> 目標機械轉速（= hz × 60 / pp）
//   amp <v>     振幅 0～0.30                    ramp <v> 爬升速率（電氣 Hz/秒）
//   pwm 31|4    31.4 kHz 或 3.92 kHz            pp <n> 磁極對數（只影響 rpm 換算）
//   drv l298n|drv8833  切換驅動板（先停車）
//   step        步進診斷：停轉，電氣角前進 60° 並固定（用電表量三相）
//   hold        目前電氣角固定通電              ?      狀態
//   回覆 ok …／err …，接著一行狀態：S run=… mode=… hz=… tgt=… rpm=… amp=… …
//   上電後不會自己轉，要送 go。

#include <math.h>

const uint8_t IN2_U = 9, IN2_V = 10, IN2_W = 11;   // PWM 腳（L298N 的 IN1／IN2／IN3）
const uint8_t IN1_U = 4, IN1_V = 7,  IN1_W = 8;    // 只有 DRV8833 用：1 = 這相通電
const uint8_t PIN_SLP = 12;                         // 只有 DRV8833 用：兩片 STBY

const float AMP_MAX = 0.30;
const float HZ_START = 2.0;                         // 起轉頻率：慢到一定拖得動
const float HZ_MIN = 0.5, HZ_MAX = 600.0;           // 600 Hz = 6000 rpm（6 對極）

float amp = 0.06;
float tgtHz = 20.0;
float rampHz = 3.0;                                 // 爬太快會失步；3 Hz/s 實測沒有在爬升中失步
int   pp = 6;                                       // 光碟主軸常見 9 線圈 12 極 = 6 對；換馬達要重數
int   dir = +1;
uint8_t pwmSel = 31;
bool l298 = false;                                  // true：PWM 不反相、沒有「放開」狀態

enum Mode { OFF, RUN, HOLD, BRAKE };
Mode mode = OFF;
float hz = 0;
uint32_t phase = 0;                                 // 2^32 = 一個電氣週期，溢位歸零 = 轉完一圈
uint32_t lastUs = 0, lastPrint = 0;

int8_t SINE[256];                                   // sin × 127，開機算一次

uint8_t duty(uint8_t idx) { return (uint8_t)(127 + (int)(SINE[idx] * amp)); }   // 50 % ± A·sin
uint8_t outDuty(uint8_t d) { return l298 ? d : 255 - d; }                      // DRV8833 反相

void setPwmFreq(uint8_t sel) {
  uint8_t cs = (sel == 4) ? 0x02 : 0x01;            // ÷8 = 3.92 kHz、÷1 = 31.37 kHz（相位校正 8 位元）
  TCCR1B = (TCCR1B & 0xF8) | cs;                    // Timer1：D9、D10
  TCCR2B = (TCCR2B & 0xF8) | cs;                    // Timer2：D11
  pwmSel = (sel == 4) ? 4 : 31;
}

void wake() {
  if (digitalRead(PIN_SLP) == LOW) { digitalWrite(PIN_SLP, HIGH); delay(2); }   // nSLEEP 拉高後約 1 ms 可用
  digitalWrite(IN1_U, HIGH); digitalWrite(IN1_V, HIGH); digitalWrite(IN1_W, HIGH);
}

uint8_t applyPhase() {
  uint8_t i = phase >> 24;
  analogWrite(IN2_U, outDuty(duty(i)));
  analogWrite(IN2_V, outDuty(duty((uint8_t)(i + 85))));    // +120°（256/3 ≈ 85.3）
  analogWrite(IN2_W, outDuty(duty((uint8_t)(i + 171))));   // +240°
  return i;
}

void outOff() {                                     // DRV8833：IN1=IN2=0 → Z，再睡；L298N：IN 全低 = 接地
  digitalWrite(IN2_U, LOW); digitalWrite(IN2_V, LOW); digitalWrite(IN2_W, LOW);
  digitalWrite(IN1_U, LOW); digitalWrite(IN1_V, LOW); digitalWrite(IN1_W, LOW);
  digitalWrite(PIN_SLP, LOW);
}

void status() {
  Serial.print(F("S run="));  Serial.print(mode == RUN ? 1 : 0);
  Serial.print(F(" mode="));  Serial.print(mode == OFF ? F("off") : mode == RUN ? F("run") : mode == HOLD ? F("hold") : F("brake"));
  Serial.print(F(" hz="));    Serial.print(hz, 2);
  Serial.print(F(" tgt="));   Serial.print(tgtHz, 2);
  Serial.print(F(" rpm="));   Serial.print(hz * 60.0 / pp, 0);
  Serial.print(F(" amp="));   Serial.print(amp, 3);
  Serial.print(F(" ramp="));  Serial.print(rampHz, 2);
  Serial.print(F(" dir="));   Serial.print(dir);
  Serial.print(F(" pwm="));   Serial.print(pwmSel);
  Serial.print(F(" pp="));    Serial.print(pp);
  Serial.print(F(" drv="));   Serial.print(l298 ? F("l298n") : F("drv8833"));
  Serial.print(F(" idx="));   Serial.println((uint8_t)(phase >> 24));
}

void goRun() { wake(); hz = HZ_START; mode = RUN; lastUs = micros(); }
void stopOff() { mode = OFF; hz = 0; outOff(); }

void handleLine(char *s) {
  char *arg = strchr(s, ' ');
  float v = 0; bool has = false;
  if (arg) { *arg++ = 0; v = atof(arg); has = true; }

  if (!strcmp(s, "go"))         { if (amp <= 0) { Serial.println(F("err amp=0")); return; } goRun(); }
  else if (!strcmp(s, "x"))     { stopOff(); }
  else if (!strcmp(s, "brake")) { wake(); mode = BRAKE; hz = 0;
                                  uint8_t lv = l298 ? LOW : HIGH;   // 都是三相接地：DRV8833 IN1=IN2=1、L298N IN=0
                                  digitalWrite(IN2_U, lv); digitalWrite(IN2_V, lv); digitalWrite(IN2_W, lv); }
  else if (!strcmp(s, "drv") && arg)  { stopOff(); l298 = !strcmp(arg, "l298n"); }
  else if (!strcmp(s, "hz") && has)   { tgtHz = constrain(v, HZ_MIN, HZ_MAX); }
  else if (!strcmp(s, "rpm") && has)  { tgtHz = constrain(v * pp / 60.0, HZ_MIN, HZ_MAX); }
  else if (!strcmp(s, "amp") && has)  { if (v > AMP_MAX) { Serial.println(F("err amp>0.30")); return; }
                                        amp = max(v, 0.0); if (mode == HOLD) applyPhase(); }
  else if (!strcmp(s, "ramp") && has) { rampHz = constrain(v, 0.1, 200.0); }
  else if (!strcmp(s, "rev"))   { bool was = (mode == RUN); stopOff(); dir = -dir; if (was) { delay(500); goRun(); } }
  else if (!strcmp(s, "pwm") && has)  { setPwmFreq((uint8_t)v); }
  else if (!strcmp(s, "step"))  { wake(); mode = HOLD; hz = 0; phase += 715827883UL;   // 2^32 / 6 = 60°
                                  uint8_t i = applyPhase();
                                  Serial.print(F("step idx=")); Serial.print(i);
                                  Serial.print(F(" U=")); Serial.print(duty(i));
                                  Serial.print(F(" V=")); Serial.print(duty((uint8_t)(i + 85)));
                                  Serial.print(F(" W=")); Serial.println(duty((uint8_t)(i + 171))); }
  else if (!strcmp(s, "hold"))  { wake(); mode = HOLD; hz = 0; applyPhase(); }
  else if (!strcmp(s, "pp") && has)   { pp = constrain((int)v, 1, 50); }
  else if (!strcmp(s, "?"))     { status(); return; }
  else { Serial.print(F("err unknown: ")); Serial.println(s); return; }

  Serial.print(F("ok ")); Serial.println(s);
  status();
}

void readSerial() {
  static char buf[32];
  static uint8_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (n) { buf[n] = 0; handleLine(buf); n = 0; } }
    // 只收可列印字元：開埠瞬間可能收到雜訊位元組，第一個指令會變成「????drv」被拒
    else if (c >= 0x20 && c <= 0x7E && n < sizeof(buf) - 1) buf[n++] = c;
  }
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 256; i++) SINE[i] = (int8_t)lround(127.0 * sin(2 * M_PI * i / 256.0));
  pinMode(IN2_U, OUTPUT); pinMode(IN2_V, OUTPUT); pinMode(IN2_W, OUTPUT);
  pinMode(IN1_U, OUTPUT); pinMode(IN1_V, OUTPUT); pinMode(IN1_W, OUTPUT);
  pinMode(PIN_SLP, OUTPUT);
  analogWrite(IN2_U, 0); analogWrite(IN2_V, 0); analogWrite(IN2_W, 0);  // 先讓 Arduino 設好 PWM 模式，再只改預除頻
  outOff();
  setPwmFreq(31);
  Serial.println(F("bldc_sine ready (outputs off, send 'go' to start)"));
  status();
}

void loop() {
  readSerial();
  if (mode != RUN) return;

  uint32_t now = micros();
  uint32_t dt = now - lastUs;                       // 用經過時間算，迴圈變慢只會讓波形變粗，頻率不跑
  lastUs = now;

  float st = rampHz * dt * 1e-6;
  if (hz < tgtHz) hz = min(hz + st, tgtHz);
  else if (hz > tgtHz) hz = max(hz - st, tgtHz);

  uint32_t inc = (uint32_t)(hz * 4294.967296 * dt);   // 每微秒 hz × 2^32 / 1e6
  if (dir > 0) phase += inc; else phase -= inc;
  applyPhase();

  if (millis() - lastPrint >= 500) { lastPrint = millis(); status(); }
}
