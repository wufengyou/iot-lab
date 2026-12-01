// 光碟機滑台微型步進用 d1（MH Electronics 盾板：2× L293D + 74HC595，Adafruit Motor Shield V1 山寨版）定扭力半步驅動。
// 動作和 firmware/zk5ad_step（MOTOR_CD ＋ HALF_STEP，11-13 驗證過）一樣，只換驅動板 —— 拿來比兩塊板子，順便驗 d1 的 M2。
//
// ✅ 2026-11-13 【測】：EXT_PWR 12 V、DUTY 70／98、640 半步置中來回 → 會動（目視）。d1 的 M2 第一次驗證通過。
//    ⚠ 第一次只插 USB、沒接 EXT_PWR → 完全不動：L293D 的馬達電源只從 EXT_PWR 來。
//
// 腳位：Motor Shield v1 相容板（本單元簡稱 d1）的標準對應（M1 先前用風扇驗過；M2 這次第一次驗）。
//   74HC595：LATCH D12、CLK D4、OE D7（低態有效）、DATA D8。
//   M1：595 bit 2／3，L293D EN = D11（PWM）；M2：595 bit 1／4，EN = D3（PWM）。D11、D3 都是 Timer2，約 490 Hz。
// 為什麼方向用 595、電流用 EN：方向腳經移位暫存器，改一次要 shiftOut 8 位元，太慢不能拿來送 PWM；
//   EN 腳直連 Uno 的 PWM 腳 → 用 EN 的佔空比當平均電壓限流。半步裡「不通電」的那一相直接把 EN 關掉（輸出高阻抗）。
//
// 限流：L293D 沒有限流，壓降約 1.5～2.5 V【型錄，d1 未量】。
//   12 V 電源、壓降取 2 V → 線圈上約 10 V × 佔空比。目標和 ZK-5AD 版一樣約 0.26 A → 2.8 V → DUTY ≈ 2.8/10 × 255 ≈ 70。
//   壓降若只有 1.5 V：10.5 × 70/255 / 10.8 ≈ 0.27 A → 對壓降不敏感。
//   電源若改 5 V：5 − 2 = 3 V 全開 ≈ 0.28 A → DUTY 改 255 即可（更安全：程式出錯最壞也只有這麼多）。
//
// 接線：
//   d1 直接插在 Uno 上（佔用 D3～D8、D11、D12）→ 先拆掉 ZK-5AD／L298N 接在 Uno 的線。
//   線圈 A（10.8 Ω 那一對）→ M1 兩個端子；線圈 B → M2 兩個端子。M1／M2 中間的 GND 端子不用。
//   外部電源接 EXT_PWR（+M／GND），**PWR 跳線帽拔掉**（插著時馬達電源也會餵 Arduino）；Uno 用 USB 供電。
//
// 行程：640 半步（= 320 全步），以上電位置為中心來回 —— ZK-5AD 版用這個值沒撞底。上電前把滑台推到中間。

#define LATCH  12
#define CLK    4
#define OE     7     // 74HC595 輸出致能，低態有效
#define DATA   8

const uint8_t A_BIT1 = 2, A_BIT2 = 3, A_EN = 11;   // 線圈 A = M1
const uint8_t B_BIT1 = 1, B_BIT2 = 4, B_EN = 3;    // 線圈 B = M2

const int DUTY = 70;                                 // 兩相通電格
const int DUTY_SINGLE = DUTY * 141L / 100;           // 單相格 ×1.41（定扭力半步），約 98
const int STEPS_PER_TEST = 640;                      // 半步
const unsigned int MS_PER_STEP = 5;                  // 200 半步/秒 = 100 全步/秒，和 ZK-5AD 版一樣

// 半步換相表：{線圈 A, 線圈 B}，+1 正向、-1 反向、0 不通電
const int8_t SEQ[8][2] = {
  {+1,  0}, {+1, +1}, { 0, +1}, {-1, +1},
  {-1,  0}, {-1, -1}, { 0, -1}, {+1, -1},
};

int phase = 1;
uint8_t latchState = 0;

void latchTx() {
  digitalWrite(LATCH, LOW);
  shiftOut(DATA, CLK, MSBFIRST, latchState);
  digitalWrite(LATCH, HIGH);
}

void setBits(uint8_t b1, uint8_t b2, int8_t dir) {
  latchState &= ~(_BV(b1) | _BV(b2));
  if (dir > 0) latchState |= _BV(b1);
  if (dir < 0) latchState |= _BV(b2);
}

void applyPhase() {
  int8_t a = SEQ[phase][0], b = SEQ[phase][1];
  int duty = (a != 0 && b != 0) ? DUTY : DUTY_SINGLE;
  // 先關 EN 再改方向，避免方向切換那一瞬間以舊佔空比推反向電流
  analogWrite(A_EN, 0); analogWrite(B_EN, 0);
  setBits(A_BIT1, A_BIT2, a);
  setBits(B_BIT1, B_BIT2, b);
  latchTx();
  analogWrite(A_EN, a ? duty : 0);
  analogWrite(B_EN, b ? duty : 0);
}

// 每段走完就斷電：沒有限流，一直通電會燙
void release() {
  analogWrite(A_EN, 0); analogWrite(B_EN, 0);
  latchState = 0;
  latchTx();
}

void steps(long n, int dir, unsigned int ms) {
  for (long i = 0; i < n; i++) {
    phase = (phase + dir + 8) % 8;
    applyPhase();
    delay(ms);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(A_EN, OUTPUT); pinMode(B_EN, OUTPUT);
  digitalWrite(A_EN, LOW); digitalWrite(B_EN, LOW);  // 先關 L293D，再碰 595
  pinMode(LATCH, OUTPUT); pinMode(CLK, OUTPUT); pinMode(DATA, OUTPUT); pinMode(OE, OUTPUT);
  latchState = 0; latchTx();
  digitalWrite(OE, LOW);                             // 595 輸出開（內容是全 0）
  delay(2000);
  Serial.print(F("d1_step: CD sled, HALF, duty=")); Serial.print(DUTY);
  Serial.print(F("/")); Serial.println(DUTY_SINGLE);
  Serial.println(F("hold 2 s, then 8 slow half-steps @1/s"));
  applyPhase();
  delay(2000);                                       // 保持力測試
  for (int i = 0; i < 8; i++) {
    steps(1, +1, 1000);
    Serial.print(F("slow step ")); Serial.println(i + 1);
  }
  steps(8 + STEPS_PER_TEST / 2, -1, MS_PER_STEP);    // 置中
  release();
  delay(1000);
  Serial.print(F("now ")); Serial.print(STEPS_PER_TEST); Serial.println(F(" half-steps back and forth, centered"));
}

void loop() {
  Serial.print(F("CW ")); Serial.println(STEPS_PER_TEST);
  steps(STEPS_PER_TEST, +1, MS_PER_STEP);
  release();
  delay(1000);
  Serial.print(F("CCW ")); Serial.println(STEPS_PER_TEST);
  steps(STEPS_PER_TEST, -1, MS_PER_STEP);
  release();
  delay(1000);
}
