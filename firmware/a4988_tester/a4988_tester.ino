// A4988 單顆步進「測試台」韌體（2026-11-27）：上電不動、輸出關閉，只聽序列埠指令。
// 配 docs/a4988/index.html（Chrome Web Serial 控制面板；repo 根目錄執行 serve.cmd，開 http://127.0.0.1:8765/a4988/）。
//
// ✅ 2026-11-27【測】：R100 模組、12 V、Vref 320／456 mV 推 Vexta PH265M-31 會轉；每圈 400 步（0.9°）。
//    空載輸出 12 V；一開始「有聲音不轉」是麵包板接線接觸不良。說明：units/STEPPER-A4988.md。
//    面板 ⑤ 微步比較、⑥ 速度掃描、⑦ 重複性還沒實測。
//
// 為什麼要這支：11-12～13 在 CNC Shield V3 上，A4988 兩顆都不出力（線圈兩端 0 V），問題切到「A4988 那一側」就停了
//   （說明見 units/STEPPER-A4988.md）。
//   這次拿掉擴充板、在麵包板上每根線自己接，並把微步、速度、加速度、保持都拆成指令，讓面板一次只改一個變因。
//
// 馬達：Vexta PH265M-31，六線，標示 DC 6 V／0.85 A【馬達標籤】。
//   顏色分組（11-13 在 ZK-5AD 上跑順驗證過）：A 組 黑–黃(中)–綠、B 組 紅–白(中)–藍。
//   A4988 是雙極驅動 → 用「整組」：黑–綠 接 1A／1B、紅–藍 接 2A／2B，黃、白包起來不接。
//   標示值是半組（單極）的 → 整組串聯時同樣發熱的電流 ≈ 0.85 × 0.707 ≈ 0.6 A【推】。
//
// ⚠ 電流不是韌體設的：A4988 用模組上的可調電阻（Vref）設斬波電流上限 I = Vref ÷ (8 × Rs)【A4988 規格書】，
//   Rs 是晶片旁兩顆感測電阻（R100＝0.1 Ω、R068、R050）。面板的「電流計算機」幫你算要轉到幾 mV。
//   全步模式兩相同時通電，每相是上限的 70.7%；微步時峰值才等於上限。
//
// 腳位（刻意和 CNC Shield V3 的 X 軸相同，插回擴充板也能用；MS 腳在擴充板上是跳線帽，改了無效）：
//   STEP D2、DIR D5、EN D8（低電位致能）、MS1 D9、MS2 D10、MS3 D11
//   RESET 和 SLEEP 要在模組上互相短路：RESET 浮接時輸出不動作【規格書】，CNC Shield 上沒量過這腳。
//
// 位置單位一律是「1/16 步」（不管目前微步設定）→ 切換微步不會讓位置亂掉，面板換算成全步、角度、圈數。
//
// 指令（一行一個，115200 baud，換行結尾）。每個指令回 `ok ...` 或 `err ...`；移動結束回 `done ...`。
//   ?               狀態：S pos=…(1/16步) us=… v=… a=… v0=… hold=… to=… en=… mv=…
//   m <n>           相對移動 n 個脈衝（目前微步下的步數，可負）
//   g <p>           移到絕對位置 p（1/16 步）
//   s               立刻停（不減速）
//   r               停並關閉輸出（EN 高）
//   e               打開輸出（EN 低）並保持 —— 量線圈電壓、量保持力用
//   z               目前位置設為 0
//   us 1|2|4|8|16   微步（設 MS1～3）
//   v <脈衝/秒>      最高速度（1～20000）
//   a <脈衝/秒²>     加速度，0＝不加減速
//   v0 <脈衝/秒>     加速起始速度
//   hold 0|1        移動結束後是否保持輸出
//   to <秒>         保持輸出的自動關閉時間，0＝不自動關（A4988 有限流，但馬達仍會熱）
//   c <n> <k>       來回測試：+n、−n 個脈衝重複 k 次
//   dw <毫秒>        來回測試每段之間的停頓

const uint8_t STEP_PIN = 2, DIR_PIN = 5, EN_PIN = 8;
const uint8_t MS1 = 9, MS2 = 10, MS3 = 11;

uint8_t us = 1;                // 目前微步；上電全步（MS 腳沒接時模組內部下拉也是全步）
long pos = 0;                  // 1/16 步
float vmax = 200, accel = 0, vstart = 50;
bool holdAfter = true, energized = false;
unsigned long holdTimeoutMs = 60000, energizedAt = 0;

bool moving = false;
long moveTotal = 0, moveDone = 0;
int8_t moveDir = 1;
unsigned long nextUs = 0, moveStartMs = 0;
long cycN = 0, cycK = 0, cycI = 0;
int cycLeg = 0;
unsigned long dwellMs = 300;
bool dwelling = false;
unsigned long dwellUntil = 0;

void setEnable(bool on) {
  digitalWrite(EN_PIN, on ? LOW : HIGH);
  if (on && !energized) energizedAt = millis();
  energized = on;
}

bool setMicro(int m) {
  // MS1/MS2/MS3 真值表【A4988 規格書 Table 1】：全步 000、半步 100、1/4 010、1/8 110、1/16 111
  uint8_t b;
  switch (m) { case 1: b = 0b000; break; case 2: b = 0b001; break; case 4: b = 0b010; break;
               case 8: b = 0b011; break; case 16: b = 0b111; break; default: return false; }
  digitalWrite(MS1, b & 1); digitalWrite(MS2, (b >> 1) & 1); digitalWrite(MS3, (b >> 2) & 1);
  us = m;
  return true;
}

float speedAt(long done, long left) {
  if (accel <= 0) return vmax;
  long s = done < left ? done : left;
  float v = sqrt(vstart * vstart + 2.0 * accel * s);
  return v > vmax ? vmax : v;
}

void beginMove(long n) {
  if (n == 0) { cycK = 0; Serial.print(F("done pos=")); Serial.print(pos); Serial.println(F(" ms=0 (0 step)")); return; }
  moveDir = n > 0 ? 1 : -1;
  moveTotal = n > 0 ? n : -n;
  moveDone = 0;
  digitalWrite(DIR_PIN, moveDir > 0 ? HIGH : LOW);
  setEnable(true);
  nextUs = micros() + 2000;            // 致能後 2 ms 再走第一步，讓轉子先對齊目前相位
  moveStartMs = millis();
  moving = true;
}

void finishMove(bool aborted) {
  moving = false;
  delay(20);
  if (!holdAfter) setEnable(false);
  else energizedAt = millis();
  Serial.print(aborted ? F("stopped pos=") : F("done pos="));
  Serial.print(pos);
  Serial.print(F(" ms=")); Serial.println(millis() - moveStartMs);
}

void nextCycleLeg() {
  if (cycLeg == 1) {
    cycI++;
    Serial.print(F("cyc ")); Serial.print(cycI); Serial.print('/'); Serial.print(cycK);
    Serial.print(F(" pos=")); Serial.println(pos);
    if (cycI >= cycK) { cycK = 0; Serial.println(F("cycle end")); return; }
  }
  cycLeg ^= 1;
  dwelling = true;
  dwellUntil = millis() + dwellMs;
}

void doStep() {
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(2);                // STEP 高電位最少 1 µs【規格書】
  digitalWrite(STEP_PIN, LOW);
  pos += moveDir * (16 / us);
  moveDone++;
  long left = moveTotal - moveDone;
  if (left <= 0) {
    finishMove(false);
    if (cycK > 0) nextCycleLeg();
    return;
  }
  nextUs += (unsigned long)(1e6 / speedAt(moveDone, left));
}

void printStatus() {
  Serial.print(F("S pos=")); Serial.print(pos);
  Serial.print(F(" us=")); Serial.print(us);
  Serial.print(F(" v=")); Serial.print(vmax, 0);
  Serial.print(F(" a=")); Serial.print(accel, 0);
  Serial.print(F(" v0=")); Serial.print(vstart, 0);
  Serial.print(F(" hold=")); Serial.print(holdAfter);
  Serial.print(F(" to=")); Serial.print(holdTimeoutMs / 1000);
  Serial.print(F(" en=")); Serial.print(energized);
  Serial.print(F(" mv=")); Serial.println(moving || cycK > 0);
}

char line[48];
uint8_t lineLen = 0;

void handle(char *s) {
  char *cmd = strtok(s, " ");
  if (!cmd) return;
  char *a1 = strtok(NULL, " ");
  char *a2 = strtok(NULL, " ");
  bool busy = moving || cycK > 0;

  if (!strcmp(cmd, "?")) { printStatus(); return; }
  if (!strcmp(cmd, "s") || !strcmp(cmd, "r")) {
    bool wasCyc = cycK > 0;
    cycK = 0; dwelling = false;
    if (moving) finishMove(true);
    else if (wasCyc) { Serial.print(F("stopped pos=")); Serial.println(pos); }
    if (cmd[0] == 'r') { setEnable(false); Serial.println(F("ok released")); }
    else if (!wasCyc && !moving) Serial.println(F("ok idle"));
    return;
  }
  if (busy) { Serial.println(F("err busy (send s)")); return; }

  if (!strcmp(cmd, "m") && a1) { Serial.println(F("ok")); beginMove(atol(a1)); }
  else if (!strcmp(cmd, "g") && a1) {
    long d16 = atol(a1) - pos;
    long n = d16 * us / 16;             // 換成目前微步的脈衝數；不整除的零頭捨去
    Serial.println(F("ok")); beginMove(n);
  }
  else if (!strcmp(cmd, "z")) { pos = 0; Serial.println(F("ok pos=0")); }
  else if (!strcmp(cmd, "e")) { setEnable(true); Serial.println(F("ok en")); }
  else if (!strcmp(cmd, "us") && a1) {
    if (setMicro(atoi(a1))) { Serial.print(F("ok us=")); Serial.println(us); }
    else Serial.println(F("err us 1|2|4|8|16"));
  }
  else if (!strcmp(cmd, "v") && a1) { vmax = constrain(atof(a1), 1, 20000); Serial.print(F("ok v=")); Serial.println(vmax, 0); }
  else if (!strcmp(cmd, "a") && a1) { accel = max(0.0, atof(a1)); Serial.print(F("ok a=")); Serial.println(accel, 0); }
  else if (!strcmp(cmd, "v0") && a1) { vstart = constrain(atof(a1), 1, 20000); Serial.print(F("ok v0=")); Serial.println(vstart, 0); }
  else if (!strcmp(cmd, "hold") && a1) { holdAfter = atoi(a1) != 0; Serial.print(F("ok hold=")); Serial.println(holdAfter); }
  else if (!strcmp(cmd, "to") && a1) { holdTimeoutMs = (unsigned long)atol(a1) * 1000UL; Serial.print(F("ok to=")); Serial.println(holdTimeoutMs / 1000); }
  else if (!strcmp(cmd, "dw") && a1) { dwellMs = atol(a1); Serial.print(F("ok dw=")); Serial.println(dwellMs); }
  else if (!strcmp(cmd, "c") && a1 && a2) {
    cycN = atol(a1); cycK = atol(a2); cycI = 0; cycLeg = 0;
    if (cycN == 0 || cycK <= 0) { cycK = 0; Serial.println(F("err c n k")); return; }
    Serial.println(F("ok")); beginMove(cycN);
  }
  else { Serial.print(F("err ? ")); Serial.println(cmd); }
}

void setup() {
  pinMode(EN_PIN, OUTPUT); digitalWrite(EN_PIN, HIGH);   // 先關輸出，再碰其他腳
  pinMode(STEP_PIN, OUTPUT); digitalWrite(STEP_PIN, LOW);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(MS1, OUTPUT); pinMode(MS2, OUTPUT); pinMode(MS3, OUTPUT);
  setMicro(1);
  Serial.begin(115200);
  Serial.println(F("a4988_tester ready (send ? for status)"));
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { line[lineLen] = 0; if (lineLen) handle(line); lineLen = 0; }
    else if (lineLen < sizeof(line) - 1) line[lineLen++] = c;
  }
  if (moving && (long)(micros() - nextUs) >= 0) doStep();
  if (dwelling && !moving && (long)(millis() - dwellUntil) >= 0) {
    dwelling = false;
    beginMove(cycLeg == 0 ? cycN : -cycN);
  }
  if (energized && !moving && !dwelling && cycK == 0 && holdTimeoutMs > 0 &&
      millis() - energizedAt > holdTimeoutMs) {
    setEnable(false);
    Serial.println(F("auto-release"));
  }
}
