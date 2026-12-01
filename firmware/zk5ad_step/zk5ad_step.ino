// 2 相雙極步進用 ZK-5AD（2× TA6586）全步／半步驅動。上面切換馬達與步進模式，其他不用動。
//
// ✅ 2026-11-13 【測】：Vexta PH265M-31（六線當四線用）、12 V、DUTY 180、全步 100 步/秒 → 目視「跑得很順」。
//    每圈步數（0.9° 或 1.8°）與溫升還沒回報。
// ✅ 2026-11-13 【測】：光碟機滑台微型步進、DUTY 60、全步 40 步與 160 步來回都順 → 馬達和焊線是好的
//    （在 A4988 上兩台、兩顆驅動都不動、線圈端 0 V，問題在 A4988 那一側）。
//
// 為什麼 ZK-5AD 可以：每路兩支輸入，真值表 10 正轉／01 反轉／00 停止／11 煞車
//   【賣家資料】，和 L298N 的 IN 腳邏輯一樣 → 換相表照用。
// 為什麼要 PWM：ZK-5AD 沒有限流，TA6586 壓降又小【推，未量】→ 電源電壓幾乎全加在線圈上，
//   電流 ≈ 電源 × 佔空比 / 線圈電阻。用佔空比當「平均電壓」來限流：DUTY ≈ 目標電壓 / 電源 × 255。
//   【推】關斷期間兩腳都低（停止），電流經保護二極體回電源快速衰減 → 實際平均電流比算的小，偏安全。
// 為什麼換腳：Uno 只有 3/5/6/9/10/11 能 analogWrite；D5/D6 約 980 Hz、D9/D10 約 490 Hz，會嗡嗡叫，測試用無妨。
//
// 接線（模組排針印 GND 3V3 D0 D1 D2 D3 VT；這裡的 D0～D3 是模組的輸入腳，不是 Uno 的 D0～D3）：
//   Uno D5→模組 D0、D6→模組 D1、D9→模組 D2、D10→模組 D3；模組 GND 和 Uno GND 共地。
//   ⚠ 別接到 Uno 的 D0／D1：那是序列埠 RX／TX，會干擾燒錄與 Serial。
//   線圈 A → 第 1 路（D0/D1 控制），線圈 B → 第 2 路（D2/D3）。電源 + / − 接 12 V（模組 3～14 V）。
//   3V3、VT 兩腳用途未驗 → 都不接。程式裡的 IN1～IN4 依序對應模組的 D0～D3。

#define MOTOR_CD        // MOTOR_VEXTA 或 MOTOR_CD
#define HALF_STEP       // 註解掉就是全步

#if defined(MOTOR_VEXTA)
// Vexta PH265M-31：標示 DC 6 V／0.85 A 是單極（半組線圈）值，半組 ≈ 7 Ω【推，待量】。
//   接線：黑／綠 → 線圈 A，紅／藍 → 線圈 B；黃、白（中心抽頭）包起來不接 → 整組 ≈ 14 Ω。
//   整組串聯發同樣的熱 → 0.85 × 0.707 ≈ 0.6 A → ≈ 8.4 V → 12 V 下 DUTY ≈ 180（70 %）。
//   每圈：型號帶「M」多半是 0.9° = 400 步【推，未查型錄】→ 每段 400 全步：轉一圈＝0.9°、兩圈＝1.8°。
const char *NAME = "Vexta PH265M-31";
const int DUTY = 180;
const int STROKE_FULL = 400;              // 每段來回的長度，以「全步」為單位
const unsigned int MS_PER_FULL = 10;      // 100 全步/秒

#elif defined(MOTOR_CD)
// 光碟機讀寫頭滑台步進：兩組線圈各 10.8 Ω【測，在馬達端量】，額定未知。
//   沒有規格，先用 A4988 當時設的約 0.22 A 當目標 → 0.22 × 10.8 ≈ 2.4 V → 12 V 下 DUTY ≈ 50；
//   取 60（約 2.8 V、0.26 A），別超過 5 V 等效（DUTY 106）。
//   【推】一圈 20 步、導螺桿每圈約 3 mm、行程約 40 mm。上電前把滑台推到中間。
//   行程：40 → 160 → 320 全步。160 時還沒到兩端，再加一倍。
//   ⚠ 照【推】的 0.15 mm/步，320 步 ≈ 48 mm 已超過 40 mm 行程 → 可能撞底（會連續喀喀打滑）。
//     撞底時小電流的步進只會失步、不會壞，但置中就跑掉了 → 看到撞底就縮回來，並回報實際 mm。
//   ✅ 2026-11-13 【測】：半步、640 半步（= 320 全步）來回、DUTY 60/84 → 沒撞底、很順（目視）。
//     【推】所以 0.15 mm/步 × 320 = 48 mm 的估計偏大：不是每步更小，就是行程比 40 mm 長。實際 mm 還沒量。
const char *NAME = "CD sled stepper";
const int DUTY = 60;
const int STROKE_FULL = 320;
const unsigned int MS_PER_FULL = 10;      // 100 全步/秒 ≈ 5 圈/秒，保守

#else
#error "定義 MOTOR_VEXTA 或 MOTOR_CD"
#endif

// 半步：在全步（兩相都通電）之間插入「只有一相通電」的狀態 → 每圈步數加倍、每步移動量減半。
//   單相狀態只有一組線圈出力，扭力約剩 0.707 → 那一步的佔空比乘 1.41 補回來（定扭力半步）。
//   兩組線圈的總發熱：兩相 2 × I² ≈ 單相 (1.41 I)² → 兩種狀態一樣熱。
#if defined(HALF_STEP)
const int STEP_INC = 1;                   // 換相表一次走一格（8 個狀態全用）
const int SUB = 2;                        // 每個全步 = 2 個半步
#else
const int STEP_INC = 2;                   // 只用兩相通電的奇數狀態 = 全步
const int SUB = 1;
#endif
const int DUTY_SINGLE = (DUTY * 141L / 100) > 255 ? 255 : (DUTY * 141L / 100);
const int STEPS_PER_TEST = STROKE_FULL * SUB;
const unsigned int MS_PER_STEP = MS_PER_FULL / SUB;   // 半步時每步時間減半 → 線速度不變

const int IN1 = 5, IN2 = 6, IN3 = 9, IN4 = 10;

// 半步換相表：{線圈 A, 線圈 B}，+1 正向通電、-1 反向、0 不通電。奇數格是全步用的兩相通電狀態。
const int8_t SEQ[8][2] = {
  {+1,  0},   // 0  A+
  {+1, +1},   // 1  A+ B+
  { 0, +1},   // 2     B+
  {-1, +1},   // 3  A- B+
  {-1,  0},   // 4  A-
  {-1, -1},   // 5  A- B-
  { 0, -1},   // 6     B-
  {+1, -1},   // 7  A+ B-
};

int phase = 1;    // 從兩相通電狀態開始，全步／半步都合法

void coil(int pinP, int pinN, int8_t dir, int duty) {
  analogWrite(pinP, dir > 0 ? duty : 0);
  analogWrite(pinN, dir < 0 ? duty : 0);
}

void applyPhase() {
  int8_t a = SEQ[phase][0], b = SEQ[phase][1];
  int duty = (a != 0 && b != 0) ? DUTY : DUTY_SINGLE;
  coil(IN1, IN2, a, duty);
  coil(IN3, IN4, b, duty);
}

// 每段走完就斷電：沒有限流，一直通電會燙
void release() {
  analogWrite(IN1, 0); analogWrite(IN2, 0);
  analogWrite(IN3, 0); analogWrite(IN4, 0);
}

void steps(long n, int dir, unsigned int ms) {
  for (long i = 0; i < n; i++) {
    phase = (phase + dir * STEP_INC + 8) % 8;
    applyPhase();
    delay(ms);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  release();
  delay(2000);                       // 上電後 2 秒才開始，來得及把手放到軸上
  Serial.print(F("zk5ad_step: ")); Serial.print(NAME);
  Serial.print(SUB == 2 ? F(" HALF") : F(" FULL"));
  Serial.print(F(" duty=")); Serial.print(DUTY);
  Serial.print(F("/")); Serial.println(DUTY_SINGLE);
  Serial.println(F("hold 2 s, then 8 slow steps @1/s"));
  applyPhase();
  delay(2000);                       // 保持力測試：這 2 秒軸應該轉不動
  for (int i = 0; i < 8; i++) {
    steps(1, +1, 1000);
    Serial.print(F("slow step ")); Serial.println(i + 1);
  }
  // 置中：退回慢步走掉的 8 步，再退半段 → loop 以上電位置為中心來回，不會整段偏向一邊撞底
  steps(8 + STEPS_PER_TEST / 2, -1, MS_PER_STEP);
  release();
  delay(1000);
  Serial.print(F("now ")); Serial.print(STEPS_PER_TEST); Serial.println(F(" steps back and forth, centered"));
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
