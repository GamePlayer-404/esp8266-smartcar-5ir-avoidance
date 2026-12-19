/*
 * ============================================================================
 *  ESP8266 智能差速车全功能固件（五路循迹 + 超声波避障 + 点灯科技 + 网页遥控配网）
 * ============================================================================
 *  参考 WiFiCar_5IR 硬件与算法，融合点灯科技 Blinker、网页配网、偏航微调与多档调速：
 *    - 电机（已按实测车头朝向校准）：
 *        左轮正转: D2 (GPIO4)    左轮反转: D1 (GPIO5)
 *        右轮正转: D4 (GPIO2)    右轮反转: D0 (GPIO16)
 *    - 五路循迹板（支持 5 路加权循迹，也可在网页里一键切黑线电平 LOW/HIGH 与左右方向）：
 *        L1(最左): D5 (GPIO14)
 *        L2(左中): D6 (GPIO12)
 *        M3(正中): D7 (GPIO13)
 *        R4(右中): A0 (模拟阈值 512)
 *        R5(最右): D9 (GPIO3/RX0，仅用于数字输入，不影响串口输出)
 *    - 超声波避障（默认 HC-SR04P 接法，也兼容单路红外避障）：
 *        TRIG: D3 (GPIO0) —— 同时安全复用板载 FLASH 键，长按 3 秒可重新配网！
 *        ECHO: D8 (GPIO15)
 * ============================================================================
 */

#define BLINKER_WIFI
#include <Blinker.h>

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <ESP8266mDNS.h>
#include <DNSServer.h>
#include <LittleFS.h>

// ===================== 电机与传感器引脚（与实测车体 + WiFiCar_5IR 严格对齐） =====================
static const uint8_t PIN_LEFT_FWD  = 4;   // D2 (GPIO4)  - 左轮正转
static const uint8_t PIN_LEFT_REV  = 5;   // D1 (GPIO5)  - 左轮反转
static const uint8_t PIN_RIGHT_FWD = 2;   // D4 (GPIO2)  - 右轮正转
static const uint8_t PIN_RIGHT_REV = 16;  // D0 (GPIO16) - 右轮反转

static const uint8_t PIN_IR1       = 14;  // D5 (GPIO14) - L1 最左
static const uint8_t PIN_IR2       = 12;  // D6 (GPIO12) - L2 左中
static const uint8_t PIN_IR3       = 13;  // D7 (GPIO13) - M3 正中
// IR4 = A0 (模拟口，默认阈值 512)
static const uint8_t PIN_IR5       = 3;   // D9 (GPIO3)  - R5 最右

static const uint8_t PIN_TRIG_BTN  = 0;   // D3 (GPIO0)  - 超声波 TRIG / 复用板载 FLASH 重配网键
static const uint8_t PIN_ECHO      = 15;  // D8 (GPIO15) - 超声波 ECHO

// ===================== 模式枚举与常量 =====================
enum RunMode : uint8_t {
  MODE_MANUAL = 0,  // 手动遥控
  MODE_TRACK  = 1,  // 五路循迹
  MODE_AVOID  = 2,  // 纯超声波避障巡航
  MODE_AUTO   = 3   // 循迹 + 避障（自动综合）
};

enum AvoidState : uint8_t {
  AV_IDLE = 0,
  AV_BACK,
  AV_TURN
};

static const char*    AP_SSID                = "SmartCar-Setup";
static const char*    AP_PASS                = "12345678";
static const uint32_t WIFI_BOOT_TIMEOUT_MS   = 15000UL;
static const uint32_t WIFI_LOST_FALLBACK_MS  = 30000UL;
static const uint32_t FLASH_HOLD_MS          = 3000UL;
static const uint32_t WEB_DEADMAN_MS         = 700UL;

static const uint32_t CFG_MAGIC              = 0x43415239UL;  // "CAR9"
static const uint16_t CFG_VERSION            = 6;
static const char*    CFG_FILE               = "/car_cfg.bin";
static const char     BUILD_STAMP[]          = __DATE__ " " __TIME__;

// motorFlags 位定义
static const uint8_t FLAG_INV_LEFT           = 0x01;
static const uint8_t FLAG_INV_RIGHT          = 0x02;
static const uint8_t FLAG_SWAP_LR            = 0x04;

// irFlags 位定义
static const uint8_t IRFLAG_BLACK_HIGH       = 0x01;  // 0=压黑线输出LOW(默认,同WiFiCar_5IR), 1=输出HIGH
static const uint8_t IRFLAG_REVERSE_DIR      = 0x02;  // 0=正常权重(-2,-1,0,1,2), 1=反转权重(若越修越偏勾选此项)
static const uint8_t IRFLAG_DISABLE_R5       = 0x04;  // 1=忽略 R5(D9)（若未接 D9 或仅接前4路）

struct RtcFlag {
  uint32_t magic;
  uint32_t forceApOnce;
};
static const uint32_t RTC_MAGIC = 0xA55A1234UL;

struct CarConfig {
  uint32_t magic;
  uint16_t version;
  uint8_t  configured;
  uint8_t  speedDrive;     // 手动速度 0~100 (默认 65)
  uint8_t  speedTurn;      // 手动转向速度 0~100 (默认 80)
  uint8_t  speedAuto;      // 循迹/避障巡航速度 0~100 (默认 58, 约合 150/255)
  int8_t   driveTrim;      // 直线偏航微调 -40~+40
  uint8_t  motorFlags;     // 电机方向校准位
  uint8_t  obsDistCm;      // 超声波避障阈值 (cm), 默认 20
  uint8_t  irFlags;        // IRFLAG_*
  uint16_t a0Thresh;       // R4(A0) 阈值, 默认 512
  char     buildStamp[28];
  char     wifiSsid[36];
  char     wifiPass[68];
  char     blinkerKey[20];
  uint32_t crc32;
};

// ===================== 全局状态 =====================
CarConfig        cfg;
ESP8266WebServer webServer(80);
DNSServer        dnsServer;

bool          apMode              = false;
bool          blinkerEnabled      = false;
bool          blinkerOnlineCache  = false;
unsigned long lastBlinkerCheckMs  = 0;
bool          mdnsCustomStarted   = false;

RunMode       runMode             = MODE_MANUAL;
uint8_t       speedDrive          = 65;
uint8_t       speedTurn           = 80;
uint8_t       speedAuto           = 58;
int8_t        driveTrim           = 0;
uint8_t       motorFlags          = 0;
String        currentDir          = "stop";
String        autoStatusText      = "手动模式";
int           curMotorL           = 0;
int           curMotorR           = 0;

bool          webDriving          = false;
unsigned long lastWebCmdMs        = 0;

// 5 路循迹与超声波实时状态
uint8_t       irBlack[5]          = {0, 0, 0, 0, 0};
int           irRaw[5]            = {1, 1, 1, 900, 1};
int           lastWeight10        = 0;     // 放大 10 倍的加权偏差 (-20..+20)
bool          lineLost            = false;
unsigned long lineLostSinceMs     = 0;

float         lastDistCm          = 999.0f;
unsigned long lastTaskMs          = 0;
unsigned long lastManualSonarMs   = 0;

// 避障状态机（参考 WiFiCar_5IR 成熟防抖状态机）
AvoidState    avState             = AV_IDLE;
unsigned long avStateSinceMs      = 0;
int           avTurnDir           = 1;
int           avConfirm           = 0;
int           avFailCount         = 0;
unsigned long avCooldownUntilMs   = 0;

// D3 按键轮询（安全复用超声波 TRIG：空闲保持 OUTPUT LOW，绝不干扰 HC-SR04）
bool          flashBtnSafe        = false;
bool          btnHeld             = false;
unsigned long btnHeldSinceMs      = 0;
unsigned long lastBtnPollMs       = 0;

unsigned long wifiDisconnectedMs  = 0;
bool          pendingRestart      = false;
unsigned long pendingRestartMs    = 0;

// 点灯科技 Blinker 控件
BlinkerButton Button1("b1");
BlinkerButton Button2("b2");
BlinkerButton Button3("b3");
BlinkerButton Button4("b4");
BlinkerButton Button5("b5");
BlinkerButton ButtonReconfig("reconfig");
BlinkerButton ButtonModeMan("m_man");
BlinkerButton ButtonModeTrk("m_trk");
BlinkerButton ButtonModeObs("m_obs");
BlinkerButton ButtonModeAuto("m_auto");
BlinkerSlider Slider1("r1");
BlinkerSlider Slider2("r2");
BlinkerSlider Slider3("r3");
BlinkerSlider Slider4("r4");

// ===================== CRC32 =====================
static uint32_t calcCrc32(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b) {
      if (crc & 1) crc = (crc >> 1) ^ 0xEDB88320UL;
      else         crc >>= 1;
    }
  }
  return ~crc;
}

static uint32_t configCrc(const CarConfig& c) {
  return calcCrc32(reinterpret_cast<const uint8_t*>(&c), offsetof(CarConfig, crc32));
}

// ===================== 底层电机驱动 =====================
static void setChannelRaw(uint8_t pinFwd, uint8_t pinRev, int pct) {
  pct = constrain(pct, -100, 100);
  if (pct == 0) {
    digitalWrite(pinFwd, HIGH);
    digitalWrite(pinRev, HIGH);
  } else if (pct > 0) {
    digitalWrite(pinRev, LOW);
    analogWrite(pinFwd, pct);
  } else {
    digitalWrite(pinFwd, LOW);
    analogWrite(pinRev, -pct);
  }
}

static void driveSides(int leftPct, int rightPct) {
  leftPct  = constrain(leftPct,  -100, 100);
  rightPct = constrain(rightPct, -100, 100);
  curMotorL = leftPct;
  curMotorR = rightPct;

  bool swapLR   = (motorFlags & FLAG_SWAP_LR) != 0;
  bool invLeft  = (motorFlags & FLAG_INV_LEFT) != 0;
  bool invRight = (motorFlags & FLAG_INV_RIGHT) != 0;

  int chA = swapLR ? rightPct : leftPct;
  int chB = swapLR ? leftPct  : rightPct;
  if (invLeft)  chA = -chA;
  if (invRight) chB = -chB;

  setChannelRaw(PIN_LEFT_FWD,  PIN_LEFT_REV,  chA);
  setChannelRaw(PIN_RIGHT_FWD, PIN_RIGHT_REV, chB);
}

static void calcTrimmedSpeeds(int baseSpd, int& leftOut, int& rightOut) {
  int t = constrain((int)driveTrim, -40, 40);
  leftOut  = (t < 0) ? (baseSpd * (100 + t) / 100) : baseSpd;
  rightOut = (t > 0) ? (baseSpd * (100 - t) / 100) : baseSpd;
}

static void carStop() {
  digitalWrite(PIN_LEFT_FWD,  HIGH);
  digitalWrite(PIN_LEFT_REV,  HIGH);
  digitalWrite(PIN_RIGHT_FWD, HIGH);
  digitalWrite(PIN_RIGHT_REV, HIGH);
  curMotorL = 0;
  curMotorR = 0;
  currentDir = "stop";
  webDriving = false;
}

static void carForwardSpd(int spd) {
  int lSpd, rSpd;
  calcTrimmedSpeeds(spd, lSpd, rSpd);
  driveSides(lSpd, rSpd);
  currentDir = "fwd";
}

static void carBackwardSpd(int spd) {
  int lSpd, rSpd;
  calcTrimmedSpeeds(spd, lSpd, rSpd);
  driveSides(-lSpd, -rSpd);
  currentDir = "back";
}

static void carForward()   { carForwardSpd(speedDrive); }
static void carBackward()  { carBackwardSpd(speedDrive); }
static void carLeft()      { driveSides(-(int)speedTurn, (int)speedTurn); currentDir = "left"; }
static void carRight()     { driveSides((int)speedTurn, -(int)speedTurn); currentDir = "right"; }
static void carTestLeft()  { driveSides((int)speedDrive, 0); currentDir = "testL"; }
static void carTestRight() { driveSides(0, (int)speedDrive); currentDir = "testR"; }

static void applyCurrentDirection() {
  if      (currentDir == "fwd")   carForward();
  else if (currentDir == "back")  carBackward();
  else if (currentDir == "left")  carLeft();
  else if (currentDir == "right") carRight();
  else if (currentDir == "testL") carTestLeft();
  else if (currentDir == "testR") carTestRight();
}

static void motorPinsInit() {
  pinMode(PIN_LEFT_FWD,  OUTPUT);
  pinMode(PIN_LEFT_REV,  OUTPUT);
  pinMode(PIN_RIGHT_FWD, OUTPUT);
  pinMode(PIN_RIGHT_REV, OUTPUT);
  analogWriteRange(100);
  analogWriteFreq(1000);
  carStop();
}

// ===================== 5 路循迹 + D3/D8 超声波 + D3 按键复用 =====================
static void sensorPinsInit() {
  pinMode(PIN_IR1, INPUT);
  pinMode(PIN_IR2, INPUT);
  pinMode(PIN_IR3, INPUT);
  pinMode(PIN_IR5, INPUT); // D9 (GPIO3) 作为第 5 路红外输入，不影响 TX 串口打印
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_TRIG_BTN, INPUT_PULLUP);
  delayMicroseconds(10);
  flashBtnSafe = (digitalRead(PIN_TRIG_BTN) == HIGH); // 仅开机未拉低时启用 FLASH 键轮询
  pinMode(PIN_TRIG_BTN, OUTPUT);
  digitalWrite(PIN_TRIG_BTN, LOW); // 空闲保持 LOW，严格符合 HC-SR04 触发时序
}

static void readAllIR() {
  bool blackHigh = (cfg.irFlags & IRFLAG_BLACK_HIGH) != 0;
  bool disableR5 = (cfg.irFlags & IRFLAG_DISABLE_R5) != 0;

  irRaw[0] = digitalRead(PIN_IR1);
  irRaw[1] = digitalRead(PIN_IR2);
  irRaw[2] = digitalRead(PIN_IR3);
  irRaw[3] = analogRead(A0);
  irRaw[4] = digitalRead(PIN_IR5);

  irBlack[0] = blackHigh ? (irRaw[0] == HIGH ? 1 : 0) : (irRaw[0] == LOW ? 1 : 0);
  irBlack[1] = blackHigh ? (irRaw[1] == HIGH ? 1 : 0) : (irRaw[1] == LOW ? 1 : 0);
  irBlack[2] = blackHigh ? (irRaw[2] == HIGH ? 1 : 0) : (irRaw[2] == LOW ? 1 : 0);
  irBlack[3] = blackHigh ? (irRaw[3] > (int)cfg.a0Thresh ? 1 : 0) : (irRaw[3] < (int)cfg.a0Thresh ? 1 : 0);
  irBlack[4] = disableR5 ? 0 : (blackHigh ? (irRaw[4] == HIGH ? 1 : 0) : (irRaw[4] == LOW ? 1 : 0));
}

// 读取 D3/D8 超声波测距（空闲保持 TRIG=LOW，与 WiFiCar_5IR 时序完全一致）
static float readUltrasonicCm() {
  if (btnHeld) return 999.0f; // 正在按 FLASH 键，跳过本次触发

  pinMode(PIN_TRIG_BTN, OUTPUT);
  digitalWrite(PIN_TRIG_BTN, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG_BTN, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG_BTN, LOW);

  unsigned long dur = pulseIn(PIN_ECHO, HIGH, 25000UL); // 25ms 超时 (~430cm)
  if (dur < 80 || dur >= 24800) return 999.0f;
  return (float)dur / 58.0f;
}

// ===================== 5 路加权循迹算法（参考 WiFiCar_5IR 并精细化） =====================
static const int IR_W10[5] = {-20, -10, 0, 10, 20}; // 放大10倍：支持 -15/-5/+5/+15 细腻过渡

static int calcLineWeight10() {
  int dirSign = (cfg.irFlags & IRFLAG_REVERSE_DIR) ? -1 : 1;
  int sum = 0, cnt = 0;
  for (int i = 0; i < 5; ++i) {
    if (irBlack[i]) {
      sum += IR_W10[i] * dirSign;
      cnt++;
    }
  }
  if (cnt == 0) return 999; // 全白 = 丢线
  return sum / cnt;         // 范围 -20..+20
}

static void stepLineFollow5IR() {
  int spd = constrain((int)speedAuto, 30, 100);
  int w10 = calcLineWeight10();

  if (w10 == 999) {
    // 全白丢线：按最后偏差方向低速原地找线，超过 1.5s 安全停车（同 WiFiCar_5IR）
    if (!lineLost) {
      lineLost = true;
      lineLostSinceMs = millis();
    }
    if (millis() - lineLostSinceMs > 1500UL) {
      carStop();
      autoStatusText = "丢线超时停止";
      return;
    }
    int dir = (lastWeight10 >= 0) ? 1 : -1;
    int ts  = constrain((spd * 62) / 100, 42, 75);
    if (dir > 0) { driveSides(ts, -ts); currentDir = "right"; }
    else         { driveSides(-ts, ts); currentDir = "left";  }
    autoStatusText = (dir > 0) ? "丢线向右找线..." : "丢线向左找线...";
    return;
  }

  lineLost = false;
  lastWeight10 = w10;

  int aw = abs(w10);
  if (aw <= 3) {
    // 正中 (M3 压线，或 L2+M3+R4 居中)：按偏航微调直行
    carForwardSpd(spd);
    autoStatusText = "循迹直行";
  } else if (aw <= 10) {
    // 轻微偏差 (L2/M3 或 L2 或 M3/R4 或 R4)：温柔前向弧线修正，绝不画龙！
    // aw=5 时内轮 68%，aw=10 时内轮 42%（若速度较慢保证外轮有足够驱动力）
    int outer = constrain((spd * 95) / 100, 42, 95);
    int inner = (aw <= 6) ? (spd * 68) / 100 : (spd * 40) / 100;
    if (w10 > 0) { driveSides(outer, inner); currentDir = "right"; autoStatusText = "循迹微右修"; }
    else         { driveSides(inner, outer); currentDir = "left";  autoStatusText = "循迹微左修"; }
  } else if (aw <= 15) {
    // 中度偏差 (L1+L2 或 R4+R5)：内轮定轴刹车(0)，外轮加力转弯
    int outer = constrain(spd + 18, 55, 95);
    if (w10 > 0) { driveSides(outer, 0); currentDir = "right"; autoStatusText = "循迹中度右转"; }
    else         { driveSides(0, outer); currentDir = "left";  autoStatusText = "循迹中度左转"; }
  } else {
    // 大偏差 (L1 或 R5 最外侧压线 / 急弯)：原地差速稳转，绝不出轨！
    int ts = constrain((spd * 85) / 100, 52, 88);
    if (w10 > 0) { driveSides(ts, -ts); currentDir = "right"; autoStatusText = "循迹大右转"; }
    else         { driveSides(-ts, ts); currentDir = "left";  autoStatusText = "循迹大左转"; }
  }
}

// ===================== 超声波避障状态机（支持纯避障 & 循迹+避障融合） =====================
static void stepObstacleTask(bool followLineWhenClear) {
  float d = readUltrasonicCm();
  lastDistCm = d;
  int spd = constrain((int)speedAuto, 35, 100);
  unsigned long now = millis();

  if (avState == AV_IDLE) {
    if ((long)(avCooldownUntilMs - now) > 0) {
      if (followLineWhenClear) stepLineFollow5IR();
      else { carForwardSpd(spd); autoStatusText = "避障巡航(冷却中)"; }
      return;
    }

    if (d < (float)cfg.obsDistCm && d > 1.0f) {
      avConfirm++;
      if (avConfirm >= 2) { // 连续 2 次确认防误触发
        avState = AV_BACK;
        avStateSinceMs = now;
        avTurnDir = (avFailCount % 2 == 0) ? 1 : -1;
        avConfirm = 0;
        autoStatusText = "发现障碍(" + String(d, 0) + "cm) 倒车避让";
      } else {
        if (followLineWhenClear) stepLineFollow5IR();
        else carForwardSpd(spd);
      }
    } else {
      avConfirm = 0;
      if (followLineWhenClear) {
        stepLineFollow5IR();
      } else {
        carForwardSpd(spd);
        autoStatusText = (d < 900.0f) ? ("避障巡航 (前方 " + String(d, 0) + "cm)") : "避障巡航 (前方畅通)";
      }
    }
  } else if (avState == AV_BACK) {
    carBackwardSpd(constrain((spd * 85) / 100, 45, 80));
    if (now - avStateSinceMs >= 280UL) {
      avState = AV_TURN;
      avStateSinceMs = now;
      autoStatusText = (avTurnDir > 0) ? "避障右转绕行" : "避障左转绕行";
    }
  } else { // AV_TURN
    int ts = constrain((int)speedTurn, 58, 95);
    if (avTurnDir > 0) { driveSides(ts, -ts); currentDir = "right"; }
    else               { driveSides(-ts, ts); currentDir = "left";  }

    bool clear   = (d > (float)cfg.obsDistCm + 6.0f);
    bool timeout = (now - avStateSinceMs > 1500UL);
    if (clear && (now - avStateSinceMs >= 260UL)) {
      avState = AV_IDLE;
      avFailCount = 0;
      avCooldownUntilMs = now + 400UL;
      lineLost = false;
      carStop();
      autoStatusText = "避障完成，恢复行驶";
    } else if (timeout) {
      avFailCount++;
      if (avFailCount >= 3) {
        carStop();
        avState = AV_IDLE;
        avFailCount = 0;
        autoStatusText = "四周受阻停车";
      } else {
        avState = AV_BACK;
        avStateSinceMs = now;
        avTurnDir = -avTurnDir;
        autoStatusText = "换方向重试避障";
      }
    }
  }
}

static const char* modeToName(RunMode m) {
  switch (m) {
    case MODE_MANUAL: return "manual";
    case MODE_TRACK:  return "track";
    case MODE_AVOID:  return "avoid";
    case MODE_AUTO:   return "auto";
    default:          return "manual";
  }
}

static void setRunMode(RunMode m) {
  carStop();
  runMode = m;
  avState = AV_IDLE;
  avConfirm = 0;
  avFailCount = 0;
  avCooldownUntilMs = 0;
  lineLost = false;
  lastWeight10 = 0;

  if      (m == MODE_MANUAL) autoStatusText = "手动模式";
  else if (m == MODE_TRACK)  autoStatusText = "五路循迹模式";
  else if (m == MODE_AVOID)  autoStatusText = "超声波避障模式";
  else if (m == MODE_AUTO)   autoStatusText = "循迹+避障自动模式";
  Serial.print(F("[MODE] 切换至: ")); Serial.println(modeToName(m));
}

// ===================== LittleFS 配置持久化 =====================
static void resetConfigStruct(CarConfig& c) {
  memset(&c, 0, sizeof(c));
  c.magic      = CFG_MAGIC;
  c.version    = CFG_VERSION;
  c.configured = 0;
  c.speedDrive = 65;
  c.speedTurn  = 80;
  c.speedAuto  = 58;
  c.driveTrim  = 0;
  c.motorFlags = 0;
  c.obsDistCm  = 20;
  c.irFlags    = 0;    // 默认：黑线=LOW(0), 正常权重方向, 启用全部5路
  c.a0Thresh   = 512;
  strncpy(c.buildStamp, BUILD_STAMP, sizeof(c.buildStamp) - 1);
  c.crc32 = configCrc(c);
}

static bool saveConfig() {
  cfg.magic      = CFG_MAGIC;
  cfg.version    = CFG_VERSION;
  strncpy(cfg.buildStamp, BUILD_STAMP, sizeof(cfg.buildStamp) - 1);
  cfg.speedDrive = speedDrive;
  cfg.speedTurn  = speedTurn;
  cfg.speedAuto  = speedAuto;
  cfg.driveTrim  = driveTrim;
  cfg.motorFlags = motorFlags;
  cfg.crc32      = configCrc(cfg);

  File f = LittleFS.open(CFG_FILE, "w");
  if (!f) return false;
  size_t w = f.write(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg));
  f.close();
  return w == sizeof(cfg);
}

static void wipeSdkWifiCredentials() {
  WiFi.persistent(true);
  WiFi.disconnect(true);
  delay(100);
  WiFi.persistent(false);
}

static bool loadOrInitConfig() {
  if (!LittleFS.begin()) {
    LittleFS.format();
    LittleFS.begin();
  }
  CarConfig tmp;
  bool valid = false;
  if (LittleFS.exists(CFG_FILE)) {
    File f = LittleFS.open(CFG_FILE, "r");
    if (f && f.size() == sizeof(CarConfig)) {
      if (f.read(reinterpret_cast<uint8_t*>(&tmp), sizeof(CarConfig)) == sizeof(CarConfig)) {
        if (tmp.magic == CFG_MAGIC && tmp.version == CFG_VERSION && tmp.crc32 == configCrc(tmp)) {
          valid = true;
        }
      }
    }
    if (f) f.close();
  }

  if (!valid || strncmp(tmp.buildStamp, BUILD_STAMP, sizeof(tmp.buildStamp)) != 0) {
    Serial.println(F("[BOOT] 新烧录固件首次启动：自动清空旧 Wi-Fi 并进入配网模式！"));
    wipeSdkWifiCredentials();
    resetConfigStruct(cfg);
    speedDrive = cfg.speedDrive;
    speedTurn  = cfg.speedTurn;
    speedAuto  = cfg.speedAuto;
    driveTrim  = cfg.driveTrim;
    motorFlags = cfg.motorFlags;
    saveConfig();
    return false;
  }

  cfg = tmp;
  cfg.wifiSsid[sizeof(cfg.wifiSsid) - 1]     = '\0';
  cfg.wifiPass[sizeof(cfg.wifiPass) - 1]     = '\0';
  cfg.blinkerKey[sizeof(cfg.blinkerKey) - 1] = '\0';
  speedDrive = (cfg.speedDrive <= 100) ? cfg.speedDrive : 65;
  speedTurn  = (cfg.speedTurn  <= 100) ? cfg.speedTurn  : 80;
  speedAuto  = (cfg.speedAuto  <= 100) ? cfg.speedAuto  : 58;
  driveTrim  = (int8_t)constrain((int)cfg.driveTrim, -40, 40);
  motorFlags = cfg.motorFlags & 0x07;
  cfg.obsDistCm = (uint8_t)constrain((int)cfg.obsDistCm, 8, 60);
  cfg.a0Thresh  = (uint16_t)constrain((int)cfg.a0Thresh, 100, 950);
  return true;
}

static bool consumeRtcForceApFlag() {
  RtcFlag rf = {0, 0};
  ESP.rtcUserMemoryRead(0, reinterpret_cast<uint32_t*>(&rf), sizeof(rf));
  if (rf.magic == RTC_MAGIC && rf.forceApOnce == 1) {
    rf.magic = 0; rf.forceApOnce = 0;
    ESP.rtcUserMemoryWrite(0, reinterpret_cast<uint32_t*>(&rf), sizeof(rf));
    return true;
  }
  return false;
}

static void setRtcForceApFlag() {
  RtcFlag rf = {RTC_MAGIC, 1};
  ESP.rtcUserMemoryWrite(0, reinterpret_cast<uint32_t*>(&rf), sizeof(rf));
}

static void scheduleRestart(uint32_t delayMs = 1200) {
  pendingRestart   = true;
  pendingRestartMs = millis() + delayMs;
}

static void triggerReconfigAndRestart(bool wipeAll) {
  setRunMode(MODE_MANUAL);
  if (wipeAll) { wipeSdkWifiCredentials(); resetConfigStruct(cfg); }
  else         { cfg.configured = 0; }
  saveConfig();
  delay(200);
  ESP.restart();
}

// 非阻塞轮询 D3 (GPIO0) 长按 3 秒重配网（仅手动模式每 150ms 极短采样，不干扰超声波 TRIG）
static void checkFlashButton() {
  if (runMode != MODE_MANUAL || !flashBtnSafe) { btnHeld = false; return; }
  unsigned long now = millis();
  if (now - lastBtnPollMs < 150UL) return;
  if (now - lastManualSonarMs < 60UL) return;
  lastBtnPollMs = now;

  pinMode(PIN_TRIG_BTN, INPUT_PULLUP);
  delayMicroseconds(2);
  bool low = (digitalRead(PIN_TRIG_BTN) == LOW);
  pinMode(PIN_TRIG_BTN, OUTPUT);
  digitalWrite(PIN_TRIG_BTN, LOW);

  if (low) {
    if (!btnHeld) {
      btnHeld = true;
      btnHeldSinceMs = now;
    } else if (now - btnHeldSinceMs >= FLASH_HOLD_MS) {
      btnHeld = false;
      Serial.println(F("[BTN] 长按 FLASH 键 3 秒，进入重新配网模式！"));
      triggerReconfigAndRestart(apMode);
    }
  } else {
    btnHeld = false;
  }
}

// ===================== 点灯科技 Blinker 回调 =====================
static void button1_callback(const String& s) { if (runMode != MODE_MANUAL) setRunMode(MODE_MANUAL); webDriving = false; if (s == BLINKER_CMD_BUTTON_PRESS) carForward();  else if (s == BLINKER_CMD_BUTTON_PRESSUP) carStop(); }
static void button2_callback(const String& s) { if (runMode != MODE_MANUAL) setRunMode(MODE_MANUAL); webDriving = false; if (s == BLINKER_CMD_BUTTON_PRESS) carBackward(); else if (s == BLINKER_CMD_BUTTON_PRESSUP) carStop(); }
static void button3_callback(const String& s) { if (runMode != MODE_MANUAL) setRunMode(MODE_MANUAL); webDriving = false; if (s == BLINKER_CMD_BUTTON_PRESS) carLeft();     else if (s == BLINKER_CMD_BUTTON_PRESSUP) carStop(); }
static void button4_callback(const String& s) { if (runMode != MODE_MANUAL) setRunMode(MODE_MANUAL); webDriving = false; if (s == BLINKER_CMD_BUTTON_PRESS) carRight();    else if (s == BLINKER_CMD_BUTTON_PRESSUP) carStop(); }
static void button5_callback(const String& s) { (void)s; Blinker.vibrate(); setRunMode(MODE_MANUAL); }
static void buttonReconfig_callback(const String& s) { if (s == BLINKER_CMD_BUTTON_TAP || s == BLINKER_CMD_BUTTON_PRESSUP) { Blinker.vibrate(); setRunMode(MODE_MANUAL); cfg.configured = 0; saveConfig(); scheduleRestart(800); } }
static void buttonModeMan_callback(const String& s)  { if (s == BLINKER_CMD_BUTTON_TAP || s == BLINKER_CMD_BUTTON_PRESS) setRunMode(MODE_MANUAL); }
static void buttonModeTrk_callback(const String& s)  { if (s == BLINKER_CMD_BUTTON_TAP || s == BLINKER_CMD_BUTTON_PRESS) setRunMode(MODE_TRACK);  }
static void buttonModeObs_callback(const String& s)  { if (s == BLINKER_CMD_BUTTON_TAP || s == BLINKER_CMD_BUTTON_PRESS) setRunMode(MODE_AVOID);  }
static void buttonModeAuto_callback(const String& s) { if (s == BLINKER_CMD_BUTTON_TAP || s == BLINKER_CMD_BUTTON_PRESS) setRunMode(MODE_AUTO);   }
static void slider1_callback(int32_t v) { speedDrive = (uint8_t)constrain(v, 0, 100); if (runMode == MODE_MANUAL && (currentDir == "fwd" || currentDir == "back")) applyCurrentDirection(); }
static void slider2_callback(int32_t v) { speedTurn  = (uint8_t)constrain(v, 0, 100); if (runMode == MODE_MANUAL && (currentDir == "left" || currentDir == "right")) applyCurrentDirection(); }
static void slider3_callback(int32_t v) { driveTrim  = (int8_t)constrain(v - 50, -40, 40); saveConfig(); if (runMode == MODE_MANUAL && (currentDir == "fwd" || currentDir == "back")) applyCurrentDirection(); }
static void slider4_callback(int32_t v) { speedAuto  = (uint8_t)constrain(v, 30, 100); saveConfig(); }
static void blinkerDataRead(const String& data) {
  if      (data == "reconfig" || data == "配网") { setRunMode(MODE_MANUAL); cfg.configured = 0; saveConfig(); scheduleRestart(900); }
  else if (data == "manual"   || data == "手动") setRunMode(MODE_MANUAL);
  else if (data == "track"    || data == "循迹") setRunMode(MODE_TRACK);
  else if (data == "avoid"    || data == "避障") setRunMode(MODE_AVOID);
  else if (data == "auto"     || data == "自动") setRunMode(MODE_AUTO);
  else if (data == "ip") Blinker.print("ip", WiFi.localIP().toString());
}

// ===================== JSON 转义 =====================
static String jsonEscape(const char* src) {
  String out;
  if (!src) return out;
  for (const char* p = src; *p; ++p) {
    char c = *p;
    if      (c == '"')  out += F("\\\"");
    else if (c == '\\') out += F("\\\\");
    else if (c == '\n') out += F("\\n");
    else if (c == '\r') out += F("\\r");
    else if (c == '\t') out += F("\\t");
    else if ((uint8_t)c >= 0x20) out += c;
  }
  return out;
}

// ===================== 网页控制台（PROGMEM） =====================
static const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>智能差速车 · 五路循迹与避障控制台</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI","PingFang SC","Microsoft YaHei",sans-serif;background:#0f172a;color:#f1f5f9;min-height:100vh;padding:10px}
.wrap{max-width:480px;margin:0 auto}
.header{background:linear-gradient(135deg,#1e293b,#1e3a5f);border:1px solid #334155;border-radius:16px;padding:12px 14px;margin-bottom:10px}
.title{font-size:17px;font-weight:700;display:flex;align-items:center;justify-content:space-between}
.badge{font-size:11px;padding:3px 9px;border-radius:999px;font-weight:600}
.badge.ap{background:#f59e0b22;color:#fbbf24;border:1px solid #f59e0b66}
.badge.sta{background:#10b98122;color:#34d399;border:1px solid #10b98166}
.meta{margin-top:6px;font-size:12px;color:#94a3b8;line-height:1.55;display:grid;grid-template-columns:1fr 1fr;gap:2px 8px}
.meta b{color:#e2e8f0;font-weight:500}
.tabs{display:grid;grid-template-columns:1fr 1fr 1fr;gap:6px;margin-bottom:10px}
.tab{border:1px solid #334155;background:#1e293b;color:#94a3b8;padding:9px 4px;border-radius:12px;font-size:13px;font-weight:600;cursor:pointer;text-align:center}
.tab.active{background:#2563eb;border-color:#3b82f6;color:#fff}
.panel{display:none;background:#1e293b;border:1px solid #334155;border-radius:16px;padding:14px}
.panel.active{display:block}
.mode-grid{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-bottom:10px}
.mbtn{padding:9px 4px;border:1px solid #334155;border-radius:10px;background:#0f172a;color:#cbd5e1;font-size:12px;font-weight:700;cursor:pointer;text-align:center}
.mbtn.active{background:#10b981;border-color:#34d399;color:#06281c}
.auto-bar{background:#0f172a;border:1px solid #334155;border-radius:10px;padding:8px 10px;margin-bottom:10px;font-size:12px;display:flex;justify-content:space-between;align-items:center}
.auto-bar b{color:#38bdf8}
.ir-bar{display:grid;grid-template-columns:repeat(5,1fr);gap:6px;margin-bottom:10px}
.ir-dot{background:#0f172a;border:1px solid #334155;border-radius:10px;padding:7px 2px;text-align:center;font-size:12px;color:#94a3b8;font-weight:700}
.ir-dot small{display:block;font-size:10px;font-weight:400;margin-top:2px;opacity:.85}
.ir-dot.on{background:#16a34a;border-color:#4ade80;color:#fff;box-shadow:0 0 10px #22c55e66}
.dpad{display:grid;grid-template-columns:repeat(3,1fr);gap:9px;max-width:290px;margin:4px auto 12px;touch-action:none;user-select:none;-webkit-user-select:none}
.cbtn{height:68px;border:none;border-radius:15px;font-size:15px;font-weight:700;color:#fff;background:#334155;box-shadow:0 4px 0 #0f172a;cursor:pointer;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:1px;touch-action:none;user-select:none;-webkit-user-select:none}
.cbtn span{font-size:20px;line-height:1}
.cbtn.on,.cbtn:active{transform:translateY(3px);box-shadow:0 1px 0 #0f172a;background:#2563eb}
.cbtn.stop{background:#dc2626;box-shadow:0 4px 0 #7f1d1d}
.cbtn.stop:active{background:#ef4444}
.cbtn.mini{height:40px;font-size:12px;border-radius:10px;background:#0f766e}
.gears{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-bottom:10px}
.gbtn{padding:7px 4px;border:1px solid #475569;border-radius:8px;background:#0f172a;color:#cbd5e1;font-size:12px;font-weight:600;cursor:pointer}
.gbtn.active{background:#2563eb;border-color:#60a5fa;color:#fff}
.slider-box{background:#0f172a;border-radius:12px;padding:10px 12px;margin-bottom:8px}
.slider-row{display:flex;justify-content:space-between;align-items:center;font-size:12px;color:#cbd5e1;margin-bottom:5px}
.trim-sub{display:flex;justify-content:space-between;font-size:11px;color:#64748b;margin-top:3px}
input[type=range]{width:100%;accent-color:#3b82f6;height:6px}
.cal-box{background:#0f172a;border:1px solid #334155;border-radius:12px;padding:10px 12px;margin-top:8px}
.cal-box summary{font-size:13px;font-weight:600;color:#93c5fd;cursor:pointer;user-select:none}
.cal-body{margin-top:10px}
.chk-grid{display:grid;grid-template-columns:1fr 1fr 1fr;gap:6px;margin:8px 0}
.chk-pill{display:flex;align-items:center;gap:4px;font-size:12px;color:#cbd5e1;background:#1e293b;padding:7px 6px;border-radius:8px;cursor:pointer}
.hint{font-size:11px;color:#94a3b8;text-align:center;margin-top:8px;line-height:1.5}
.field{margin-bottom:10px}
.field label{display:block;font-size:12px;color:#cbd5e1;margin-bottom:4px;font-weight:600}
.field input[type=text],.field input[type=password],.field input[type=number]{width:100%;padding:9px 10px;border-radius:10px;border:1px solid #475569;background:#0f172a;color:#f8fafc;font-size:14px;outline:none}
.pw-wrap{position:relative}
.pw-eye{position:absolute;right:8px;top:50%;transform:translateY(-50%);background:none;border:none;color:#94a3b8;font-size:12px;cursor:pointer;padding:4px 6px}
.btn{width:100%;padding:10px;border:none;border-radius:11px;font-size:14px;font-weight:600;cursor:pointer;margin-top:6px}
.btn-primary{background:#2563eb;color:#fff}
.btn-scan{background:#0f766e;color:#fff;margin-top:0;margin-bottom:10px}
.btn-warn{background:#b45309;color:#fff}
.btn-danger{background:#991b1b;color:#fff}
.btn-sub{background:#334155;color:#e2e8f0;padding:8px;font-size:12px}
.btn:disabled{opacity:.55;cursor:not-allowed}
.scan-list{max-height:170px;overflow-y:auto;margin-bottom:10px;border:1px solid #334155;border-radius:10px;background:#0f172a;display:none}
.scan-item{padding:9px 11px;border-bottom:1px solid #1e293b;display:flex;justify-content:space-between;align-items:center;cursor:pointer;font-size:13px}
.scan-item:last-child{border-bottom:none}
.rssi{font-size:12px;color:#38bdf8}
.chk{display:flex;align-items:center;gap:6px;font-size:12px;color:#cbd5e1;margin-top:8px}
.msg{margin-top:8px;padding:9px 11px;border-radius:10px;font-size:12px;line-height:1.5;display:none}
.msg.ok{background:#065f46;color:#d1fae5;display:block}
.msg.err{background:#7f1d1d;color:#fee2e2;display:block}
.msg.info{background:#1e3a5f;color:#dbeafe;display:block}
.row2{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:6px}
</style>
</head>
<body>
<div class="wrap">
  <div class="header">
    <div class="title">
      <span>🚗 五路循迹·避障智能车</span>
      <span id="modeBadge" class="badge ap">读取中...</span>
    </div>
    <div class="meta">
      <div>网络：<b id="mSsid">-</b></div>
      <div>IP：<b id="mIp">-</b></div>
      <div>超声波(D3/D8)：<b id="mDist">-- cm</b></div>
      <div>电机(左/右)：<b id="mOut">0 / 0</b></div>
    </div>
  </div>

  <div class="tabs">
    <div id="tabCtrl" class="tab" onclick="switchTab('ctrl')">🎮 遥控/模式</div>
    <div id="tabSen"  class="tab" onclick="switchTab('sen')">📡 5路循迹/超声</div>
    <div id="tabWifi" class="tab" onclick="switchTab('wifi')">📶 配网/点灯</div>
  </div>

  <!-- Tab 1: 模式切换 + 遥控 + 5路实时灯 + 多档调速 -->
  <div id="panelCtrl" class="panel">
    <div class="mode-grid">
      <button class="mbtn" id="mb_manual" onclick="setMode('manual')">🕹️ 手动</button>
      <button class="mbtn" id="mb_track"  onclick="setMode('track')">〰️ 5路循迹</button>
      <button class="mbtn" id="mb_avoid"  onclick="setMode('avoid')">🛡️ 纯避障</button>
      <button class="mbtn" id="mb_auto"   onclick="setMode('auto')">🤖 循迹+避障</button>
    </div>

    <div class="auto-bar">
      <span>状态：<b id="autoTxt">手动模式</b></span>
      <span id="bStat" style="color:#94a3b8;font-size:11px"></span>
    </div>

    <!-- 5 路循迹实时指示灯（压黑线变绿，参考 WiFiCar_5IR） -->
    <div class="ir-bar">
      <div class="ir-dot" id="ir0">L1<small id="irv0">D5</small></div>
      <div class="ir-dot" id="ir1">L2<small id="irv1">D6</small></div>
      <div class="ir-dot" id="ir2">M3<small id="irv2">D7</small></div>
      <div class="ir-dot" id="ir3">R4<small id="irv3">A0</small></div>
      <div class="ir-dot" id="ir4">R5<small id="irv4">D9</small></div>
    </div>

    <div class="dpad">
      <div></div>
      <button class="cbtn" data-dir="fwd"><span>▲</span>前进</button>
      <div></div>
      <button class="cbtn" data-dir="left"><span>◀</span>左转</button>
      <button class="cbtn stop" id="btnStop"><span>■</span>急停</button>
      <button class="cbtn" data-dir="right"><span>▶</span>右转</button>
      <div></div>
      <button class="cbtn" data-dir="back"><span>▼</span>后退</button>
      <div></div>
    </div>

    <div class="gears">
      <button class="gbtn" id="g1" onclick="setGear(50,65,48)">1档 慢速</button>
      <button class="gbtn" id="g2" onclick="setGear(65,80,58)">2档 标准</button>
      <button class="gbtn" id="g3" onclick="setGear(85,92,72)">3档 快速</button>
      <button class="gbtn" id="g4" onclick="setGear(100,100,85)">4档 极速</button>
    </div>

    <div class="slider-box">
      <div class="slider-row"><span>手动前进速度 (r1)</span><b id="vDrive">65</b></div>
      <input type="range" id="sDrive" min="0" max="100" value="65">
      <div class="slider-row" style="margin-top:7px"><span>转向速度 (r2)</span><b id="vTurn">80</b></div>
      <input type="range" id="sTurn" min="0" max="100" value="80">
      <div class="slider-row" style="margin-top:7px"><span>循迹/避障巡航速度 (r4)</span><b id="vAuto">58</b></div>
      <input type="range" id="sAuto" min="30" max="100" value="58">
    </div>

    <div class="slider-box">
      <div class="slider-row"><span>直线偏航微调</span><b id="vTrim">0（居中）</b></div>
      <input type="range" id="sTrim" min="-40" max="40" value="0">
      <div class="trim-sub"><span>◀ 偏右往左拉</span><span>偏左往右拉 ▶</span></div>
      <div class="row2">
        <button class="btn btn-sub" onclick="resetTrim()">归零居中</button>
        <button class="btn btn-primary" style="padding:8px;font-size:12px" onclick="saveDriveParams()">💾 保存速度与微调</button>
      </div>
      <div id="driveMsg" class="msg"></div>
    </div>

    <details class="cal-box">
      <summary>⚙️ 单侧轮子测试与电机校准</summary>
      <div class="cal-body">
        <div class="row2" style="touch-action:none;user-select:none">
          <button class="cbtn mini" data-dir="testL">按住：仅左轮前转</button>
          <button class="cbtn mini" data-dir="testR">按住：仅右轮前转</button>
        </div>
        <div class="chk-grid">
          <label class="chk-pill"><input type="checkbox" id="chkInvL" onchange="applyFlags()"> 左轮反转</label>
          <label class="chk-pill"><input type="checkbox" id="chkInvR" onchange="applyFlags()"> 右轮反转</label>
          <label class="chk-pill"><input type="checkbox" id="chkSwap" onchange="applyFlags()"> 左右互换</label>
        </div>
      </div>
    </details>
  </div>

  <!-- Tab 2: 5路循迹校准 & 超声波诊断 -->
  <div id="panelSen" class="panel">
    <div style="font-size:13px;font-weight:700;margin-bottom:6px;color:#93c5fd">🔍 五路循迹实测（白地应全灰，压到黑线变绿）</div>
    <div class="ir-bar">
      <div class="ir-dot" id="sir0">L1(D5)<small id="sirv0">-</small></div>
      <div class="ir-dot" id="sir1">L2(D6)<small id="sirv1">-</small></div>
      <div class="ir-dot" id="sir2">M3(D7)<small id="sirv2">-</small></div>
      <div class="ir-dot" id="sir3">R4(A0)<small id="sirv3">-</small></div>
      <div class="ir-dot" id="sir4">R5(D9)<small id="sirv4">-</small></div>
    </div>

    <div class="slider-box">
      <div class="slider-row"><span>超声波实时测距 (TRIG=D3, ECHO=D8)</span><b id="sDist">-- cm</b></div>
      <div class="slider-row" style="margin-top:8px"><span>避障触发距离阈值</span><b id="vDist">20 cm</b></div>
      <input type="range" id="oDist" min="8" max="50" value="20" oninput="document.getElementById('vDist').textContent=this.value+' cm'">
      <div class="slider-row" style="margin-top:8px"><span>R4 (A0) 黑白判定阈值</span><b id="vA0">512</b></div>
      <input type="range" id="oA0" min="150" max="900" value="512" oninput="document.getElementById('vA0').textContent=this.value">
    </div>

    <label class="chk"><input type="checkbox" id="chkBlackHi"> 循迹模块「压黑线输出高电平 HIGH」（默认不勾=压黑线 LOW，若白地全绿黑线全灰请勾此项！）</label>
    <label class="chk"><input type="checkbox" id="chkRevDir"> 循迹「左右纠偏方向反转」（若循迹时越修越偏，勾此项立即修好！）</label>
    <label class="chk"><input type="checkbox" id="chkNoR5"> 忽略 R5 (D9) 通道（若没插 D9 线或 D9 误触发，勾此项屏蔽）</label>

    <button class="btn btn-primary" onclick="saveSensorCfg()">💾 保存循迹与避障参数（立即生效）</button>
    <div id="senMsg" class="msg"></div>
    <div class="hint">
      接线核对：5路循迹 OUT1~5 → <b>D5 / D6 / D7 / A0 / D9</b>；超声波 TRIG→<b>D3</b>, ECHO→<b>D8</b>。<br>
      若超声波一直显示 -- cm：检查超声波 VCC 供电(3.3V/5V，注意 HC-SR04 老版需 5V，HC-SR04P 支持 3.3V)、GND 及 D3/D8 线序是否插反。
    </div>
  </div>

  <!-- Tab 3: Wi-Fi & 点灯配网 -->
  <div id="panelWifi" class="panel">
    <button id="btnScan" class="btn btn-scan" onclick="scanWifi()">🔍 扫描附近 2.4GHz Wi-Fi</button>
    <div id="scanList" class="scan-list"></div>
    <div class="field">
      <label for="ssid">Wi-Fi 名称 (SSID)（仅支持 2.4GHz）</label>
      <input id="ssid" type="text" maxlength="32" placeholder="点击上方扫描或手动输入" autocomplete="off">
    </div>
    <div class="field">
      <label for="pass">Wi-Fi 密码（无密码留空）</label>
      <div class="pw-wrap">
        <input id="pass" type="password" maxlength="64" placeholder="输入 Wi-Fi 密码" autocomplete="off">
        <button type="button" class="pw-eye" onclick="togglePw()">显示</button>
      </div>
      <label id="keepPassWrap" class="chk" style="display:none"><input type="checkbox" id="keepPass"> 仅修改点灯秘钥，保留原 Wi-Fi 密码</label>
    </div>
    <div class="field">
      <label for="bkey">点灯科技 Blinker 秘钥（12位，可留空）</label>
      <input id="bkey" type="text" maxlength="16" placeholder="粘贴 12 位 Secret Key" autocomplete="off">
    </div>
    <button id="btnSave" class="btn btn-primary" onclick="saveCfg()">💾 保存配网并立即重启连接</button>
    <div class="row2">
      <button id="btnAp" class="btn btn-warn" onclick="enterAp()">📡 切换配网热点</button>
      <button id="btnReset" class="btn btn-danger" onclick="factoryReset()">🗑️ 清除全部配置</button>
    </div>
    <div id="cfgMsg" class="msg"></div>
  </div>
</div>

<script>
let savedSsid = '', activeDir = 'stop', hbTimer = null, spdTimer = null, firstLoad = true;
function switchTab(t) {
  ['ctrl','sen','wifi'].forEach(k => {
    const cap = k[0].toUpperCase() + k.slice(1);
    document.getElementById('tab' + cap).classList.toggle('active', t === k);
    document.getElementById('panel' + cap).classList.toggle('active', t === k);
  });
}
function showMsg(id, type, text) { const el = document.getElementById(id); el.className = 'msg ' + type; el.innerHTML = text; }
function formatTrim(v) { v = parseInt(v, 10) || 0; return v === 0 ? '0（居中）' : (v < 0 ? `${v}%（左轮减速）` : `+${v}%（右轮减速）`); }
function togglePw() { const ip = document.getElementById('pass'); ip.type = (ip.type === 'password') ? 'text' : 'password'; }
function setMode(m) { stopDrive(false); fetch('/api/mode?m=' + m, {cache:'no-store'}).then(() => loadStatus()).catch(()=>{}); }
function highlightMode(m) { ['manual','track','avoid','auto'].forEach(x => document.getElementById('mb_' + x).classList.toggle('active', x === m)); }
function updateGearBtn(d) {
  d = parseInt(d, 10);
  document.getElementById('g1').classList.toggle('active', d <= 55);
  document.getElementById('g2').classList.toggle('active', d > 55 && d <= 75);
  document.getElementById('g3').classList.toggle('active', d > 75 && d < 95);
  document.getElementById('g4').classList.toggle('active', d >= 95);
}
function setGear(d, t, a) {
  document.getElementById('sDrive').value = d; document.getElementById('vDrive').textContent = d;
  document.getElementById('sTurn').value  = t; document.getElementById('vTurn').textContent  = t;
  document.getElementById('sAuto').value  = a; document.getElementById('vAuto').textContent  = a;
  updateGearBtn(d); pushDriveParams(false).catch(()=>{});
}
function sendMove(dir) { fetch('/api/move?dir=' + dir, {cache:'no-store'}).catch(()=>{}); }
function startDrive(dir, btn) {
  if (activeDir === dir && hbTimer) return;
  stopDrive(false); activeDir = dir;
  if (btn) btn.classList.add('on');
  sendMove(dir);
  hbTimer = setInterval(() => { if (activeDir !== 'stop') sendMove(activeDir); }, 250);
}
function stopDrive(send = true) {
  if (hbTimer) { clearInterval(hbTimer); hbTimer = null; }
  document.querySelectorAll('.cbtn.on').forEach(b => b.classList.remove('on'));
  if (send && activeDir !== 'stop') sendMove('stop');
  activeDir = 'stop';
}
document.querySelectorAll('.cbtn[data-dir]').forEach(btn => {
  const dir = btn.getAttribute('data-dir');
  btn.addEventListener('pointerdown', e => { e.preventDefault(); btn.setPointerCapture && btn.setPointerCapture(e.pointerId); startDrive(dir, btn); });
  btn.addEventListener('pointerup', e => { e.preventDefault(); stopDrive(true); });
  btn.addEventListener('pointercancel', () => stopDrive(true));
  btn.addEventListener('lostpointercapture', () => stopDrive(true));
});
document.getElementById('btnStop').addEventListener('pointerdown', e => { e.preventDefault(); stopDrive(false); sendMove('stop'); setMode('manual'); });
window.addEventListener('blur', () => stopDrive(true));

const keyMap = {ArrowUp:'fwd', KeyW:'fwd', ArrowDown:'back', KeyS:'back', ArrowLeft:'left', KeyA:'left', ArrowRight:'right', KeyD:'right'};
window.addEventListener('keydown', e => {
  if (document.activeElement && document.activeElement.tagName === 'INPUT') return;
  if (e.code === 'Space') { e.preventDefault(); stopDrive(false); sendMove('stop'); setMode('manual'); return; }
  if (keyMap[e.code] && !e.repeat) { e.preventDefault(); startDrive(keyMap[e.code], document.querySelector(`.cbtn[data-dir="${keyMap[e.code]}"]`)); }
});
window.addEventListener('keyup', e => { if (keyMap[e.code]) stopDrive(true); });

function getFlags() {
  return (document.getElementById('chkInvL').checked ? 1 : 0) |
         (document.getElementById('chkInvR').checked ? 2 : 0) |
         (document.getElementById('chkSwap').checked ? 4 : 0);
}
function pushDriveParams(persist = false) {
  const d = document.getElementById('sDrive').value;
  const t = document.getElementById('sTurn').value;
  const a = document.getElementById('sAuto').value;
  const m = document.getElementById('sTrim').value;
  const f = getFlags();
  return fetch(`/api/speed?drive=${d}&turn=${t}&auto=${a}&trim=${m}&flags=${f}&save=${persist ? 1 : 0}`, {cache:'no-store'});
}
function bindSlider(id, fn) {
  const el = document.getElementById(id);
  el.addEventListener('input', () => { fn(el.value); clearTimeout(spdTimer); spdTimer = setTimeout(() => pushDriveParams(false).catch(()=>{}), 80); });
}
bindSlider('sDrive', v => { document.getElementById('vDrive').textContent = v; updateGearBtn(v); });
bindSlider('sTurn',  v => document.getElementById('vTurn').textContent = v);
bindSlider('sAuto',  v => document.getElementById('vAuto').textContent = v);
bindSlider('sTrim',  v => document.getElementById('vTrim').textContent = formatTrim(v));
function resetTrim() { document.getElementById('sTrim').value = 0; document.getElementById('vTrim').textContent = formatTrim(0); pushDriveParams(false).catch(()=>{}); }
function applyFlags() { pushDriveParams(false).catch(()=>{}); }

async function saveDriveParams() {
  try {
    const r = await pushDriveParams(true); const j = await r.json();
    if (j.ok) { showMsg('driveMsg', 'ok', '✅ 速度与偏航微调已永久保存！'); setTimeout(() => { document.getElementById('driveMsg').style.display = 'none'; }, 2500); }
  } catch (e) { showMsg('driveMsg', 'err', '保存失败'); }
}

async function saveSensorCfg() {
  const irFlags = (document.getElementById('chkBlackHi').checked ? 1 : 0) |
                  (document.getElementById('chkRevDir').checked  ? 2 : 0) |
                  (document.getElementById('chkNoR5').checked    ? 4 : 0);
  const body = new URLSearchParams({
    oDist: document.getElementById('oDist').value,
    a0Th:  document.getElementById('oA0').value,
    irFl:  irFlags
  });
  try {
    const r = await fetch('/api/sensors', {method:'POST', body});
    const j = await r.json();
    if (j.ok) { showMsg('senMsg', 'ok', '✅ 循迹与避障参数已保存并立即生效！'); setTimeout(() => { document.getElementById('senMsg').style.display = 'none'; }, 2500); }
    else showMsg('senMsg', 'err', '保存失败');
  } catch (e) { showMsg('senMsg', 'err', '通信失败'); }
}

async function loadStatus() {
  try {
    const r = await fetch('/api/status', {cache:'no-store'});
    const s = await r.json();
    const badge = document.getElementById('modeBadge');
    if (s.mode === 'ap') { badge.textContent = '热点直连'; badge.className = 'badge ap'; document.getElementById('mSsid').textContent = s.apSsid; document.getElementById('btnAp').style.display = 'none'; }
    else { badge.textContent = '局域网在线'; badge.className = 'badge sta'; document.getElementById('mSsid').textContent = s.ssid; document.getElementById('btnAp').style.display = ''; }
    document.getElementById('mIp').textContent = s.ip;
    const distStr = (s.dist > 900) ? '-- cm (无回波)' : (s.dist.toFixed(1) + ' cm');
    document.getElementById('mDist').textContent = distStr;
    document.getElementById('sDist').textContent = distStr;
    document.getElementById('mOut').textContent = `${s.ml} / ${s.mr}`;
    document.getElementById('autoTxt').textContent = s.autoTxt;
    document.getElementById('bStat').textContent = s.blinkerEnabled ? (s.blinkerOnline ? '点灯在线 ✓' : '点灯连线中') : '';
    highlightMode(s.runMode);

    for (let i = 0; i < 5; i++) {
      const on = !!s.ir[i];
      const rawTxt = (i === 3) ? `${s.raw[i]}` : (s.raw[i] ? 'H(1)' : 'L(0)');
      document.getElementById('ir' + i).className  = 'ir-dot' + (on ? ' on' : '');
      document.getElementById('irv' + i).textContent = rawTxt;
      document.getElementById('sir' + i).className = 'ir-dot' + (on ? ' on' : '');
      document.getElementById('sirv' + i).textContent = rawTxt;
    }

    if (firstLoad) {
      firstLoad = false; switchTab('ctrl');
      savedSsid = s.savedSsid || '';
      if (savedSsid) { document.getElementById('ssid').value = savedSsid; document.getElementById('keepPassWrap').style.display = 'flex'; }
      if (s.blinkerKey) document.getElementById('bkey').value = s.blinkerKey;
      document.getElementById('sDrive').value = s.drive; document.getElementById('vDrive').textContent = s.drive; updateGearBtn(s.drive);
      document.getElementById('sTurn').value  = s.turn;  document.getElementById('vTurn').textContent  = s.turn;
      document.getElementById('sAuto').value  = s.autoSpd; document.getElementById('vAuto').textContent = s.autoSpd;
      document.getElementById('sTrim').value  = s.trim || 0; document.getElementById('vTrim').textContent = formatTrim(s.trim || 0);
      const fl = s.flags || 0;
      document.getElementById('chkInvL').checked = !!(fl & 1);
      document.getElementById('chkInvR').checked = !!(fl & 2);
      document.getElementById('chkSwap').checked = !!(fl & 4);
      document.getElementById('oDist').value = s.oDist; document.getElementById('vDist').textContent = s.oDist + ' cm';
      document.getElementById('oA0').value   = s.a0Th;  document.getElementById('vA0').textContent   = s.a0Th;
      const irf = s.irFl || 0;
      document.getElementById('chkBlackHi').checked = !!(irf & 1);
      document.getElementById('chkRevDir').checked  = !!(irf & 2);
      document.getElementById('chkNoR5').checked    = !!(irf & 4);
    }
  } catch (e) {}
}

async function scanWifi() {
  const btn = document.getElementById('btnScan'), list = document.getElementById('scanList');
  btn.disabled = true; btn.textContent = '⏳ 正在扫描...';
  try {
    const r = await fetch('/api/scan', {cache:'no-store'}); const nets = await r.json();
    list.style.display = 'block'; list.innerHTML = nets.length ? '' : '<div class="scan-item">未扫描到 2.4GHz Wi-Fi</div>';
    nets.forEach(n => {
      const div = document.createElement('div'); div.className = 'scan-item';
      const s1 = document.createElement('span'); s1.textContent = (n.enc ? '🔒 ' : '🔓 ') + n.ssid;
      const s2 = document.createElement('span'); s2.className = 'rssi'; s2.textContent = n.rssi + ' dBm';
      div.appendChild(s1); div.appendChild(s2);
      div.onclick = () => { document.getElementById('ssid').value = n.ssid; document.getElementById('keepPass').checked = false; document.getElementById('pass').focus(); };
      list.appendChild(div);
    });
  } catch (e) { showMsg('cfgMsg', 'err', '扫描失败'); }
  btn.disabled = false; btn.textContent = '🔍 重新扫描 2.4GHz Wi-Fi';
}

async function saveCfg() {
  const ssid = document.getElementById('ssid').value.trim(), pass = document.getElementById('pass').value, key = document.getElementById('bkey').value.trim();
  const keepPass = document.getElementById('keepPass').checked && ssid === savedSsid;
  if (!ssid) { showMsg('cfgMsg', 'err', '请输入 Wi-Fi 名称！'); return; }
  if (key.length > 0 && key.length !== 12) { showMsg('cfgMsg', 'err', '点灯秘钥必须为 12 位或留空！'); return; }
  document.getElementById('btnSave').disabled = true;
  showMsg('cfgMsg', 'info', '正在保存配置并重启...');
  try {
    const r = await fetch('/api/save', {method:'POST', body: new URLSearchParams({ssid, pass, key, keepPass: keepPass ? '1' : '0'})});
    const res = await r.json();
    if (res.ok) showMsg('cfgMsg', 'ok', '✅ 已保存！小车正在重启并连接 <b>' + ssid + '</b>。');
    else { showMsg('cfgMsg', 'err', res.msg || '保存失败'); document.getElementById('btnSave').disabled = false; }
  } catch (e) { showMsg('cfgMsg', 'ok', '配置已发送，小车正在重启。'); }
}
function enterAp() { if (confirm('确认切换到配网热点 SmartCar-Setup？')) { showMsg('cfgMsg', 'info', '重启中...'); fetch('/api/ap', {method:'POST'}).catch(()=>{}); } }
function factoryReset() { if (confirm('确认清空全部配置？')) { showMsg('cfgMsg', 'info', '重置中...'); fetch('/api/reset', {method:'POST'}).catch(()=>{}); } }

loadStatus();
setInterval(loadStatus, 450);
</script>
</body>
</html>)rawliteral";

// ===================== HTTP 路由 =====================
static void handleRoot() { webServer.send_P(200, "text/html; charset=utf-8", INDEX_HTML); }
static void handleCaptivePortal() {
  if (apMode) { webServer.sendHeader("Location", String("http://") + WiFi.softAPIP().toString() + "/", true); webServer.send(302, "text/plain", ""); }
  else handleRoot();
}

static void handleApiStatus() {
  String ip = apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
  String curSsid = apMode ? String(AP_SSID) : WiFi.SSID();
  bool bOnline = blinkerEnabled && blinkerOnlineCache;

  String j = "{";
  j += "\"mode\":\"" + String(apMode ? "ap" : "sta") + "\",";
  j += "\"runMode\":\"" + String(modeToName(runMode)) + "\",";
  j += "\"autoTxt\":\"" + jsonEscape(autoStatusText.c_str()) + "\",";
  j += "\"ssid\":\"" + jsonEscape(curSsid.c_str()) + "\",";
  j += "\"savedSsid\":\"" + jsonEscape(cfg.wifiSsid) + "\",";
  j += "\"apSsid\":\"" + String(AP_SSID) + "\",";
  j += "\"ip\":\"" + ip + "\",";
  j += "\"blinkerKey\":\"" + jsonEscape(cfg.blinkerKey) + "\",";
  j += "\"blinkerEnabled\":" + String(blinkerEnabled ? "true" : "false") + ",";
  j += "\"blinkerOnline\":" + String(bOnline ? "true" : "false") + ",";
  j += "\"drive\":" + String(speedDrive) + ",\"turn\":" + String(speedTurn) + ",\"autoSpd\":" + String(speedAuto) + ",";
  j += "\"trim\":" + String(driveTrim) + ",\"flags\":" + String(motorFlags) + ",";
  j += "\"ml\":" + String(curMotorL) + ",\"mr\":" + String(curMotorR) + ",";
  j += "\"dist\":" + String(lastDistCm, 1) + ",\"oDist\":" + String(cfg.obsDistCm) + ",";
  j += "\"a0Th\":" + String(cfg.a0Thresh) + ",\"irFl\":" + String(cfg.irFlags) + ",";
  j += "\"ir\":[" + String(irBlack[0]) + "," + String(irBlack[1]) + "," + String(irBlack[2]) + "," + String(irBlack[3]) + "," + String(irBlack[4]) + "],";
  j += "\"raw\":[" + String(irRaw[0]) + "," + String(irRaw[1]) + "," + String(irRaw[2]) + "," + String(irRaw[3]) + "," + String(irRaw[4]) + "],";
  j += "\"heap\":" + String(ESP.getFreeHeap());
  j += "}";
  webServer.send(200, "application/json; charset=utf-8", j);
}

static void handleApiMode() {
  String m = webServer.arg("m");
  if      (m == "track") setRunMode(MODE_TRACK);
  else if (m == "avoid") setRunMode(MODE_AVOID);
  else if (m == "auto")  setRunMode(MODE_AUTO);
  else                   setRunMode(MODE_MANUAL);
  webServer.send(200, "application/json", "{\"ok\":true,\"runMode\":\"" + String(modeToName(runMode)) + "\"}");
}

static void handleApiSensors() {
  if (webServer.hasArg("oDist")) cfg.obsDistCm = (uint8_t)constrain(webServer.arg("oDist").toInt(), 8, 60);
  if (webServer.hasArg("a0Th"))  cfg.a0Thresh  = (uint16_t)constrain(webServer.arg("a0Th").toInt(), 100, 950);
  if (webServer.hasArg("irFl"))  cfg.irFlags   = (uint8_t)(webServer.arg("irFl").toInt() & 0x07);
  bool ok = saveConfig();
  webServer.send(200, "application/json", "{\"ok\":" + String(ok ? "true" : "false") + "}");
}

static void handleApiScan() {
  setRunMode(MODE_MANUAL);
  int n = WiFi.scanNetworks(false, false);
  struct NetInfo { String ssid; int32_t rssi; bool enc; };
  NetInfo list[20]; int count = 0;
  for (int i = 0; i < n; ++i) {
    String s = WiFi.SSID(i); if (!s.length()) continue;
    int32_t r = WiFi.RSSI(i); bool enc = (WiFi.encryptionType(i) != ENC_TYPE_NONE);
    int dup = -1; for (int j = 0; j < count; ++j) if (list[j].ssid == s) { dup = j; break; }
    if (dup >= 0) { if (r > list[dup].rssi) { list[dup].rssi = r; list[dup].enc = enc; } }
    else if (count < 20) list[count++] = {s, r, enc};
  }
  WiFi.scanDelete();
  for (int i = 0; i < count - 1; ++i)
    for (int j = i + 1; j < count; ++j)
      if (list[j].rssi > list[i].rssi) { NetInfo t = list[i]; list[i] = list[j]; list[j] = t; }
  String j = "[";
  for (int i = 0; i < count; ++i) {
    if (i > 0) j += ",";
    j += "{\"ssid\":\"" + jsonEscape(list[i].ssid.c_str()) + "\",\"rssi\":" + String(list[i].rssi) + ",\"enc\":" + String(list[i].enc ? "true" : "false") + "}";
  }
  j += "]";
  webServer.send(200, "application/json; charset=utf-8", j);
}

static void handleApiMove() {
  String dir = webServer.arg("dir");
  if (runMode != MODE_MANUAL) setRunMode(MODE_MANUAL);
  if      (dir == "fwd")   { carForward();   webDriving = true;  lastWebCmdMs = millis(); }
  else if (dir == "back")  { carBackward();  webDriving = true;  lastWebCmdMs = millis(); }
  else if (dir == "left")  { carLeft();      webDriving = true;  lastWebCmdMs = millis(); }
  else if (dir == "right") { carRight();     webDriving = true;  lastWebCmdMs = millis(); }
  else if (dir == "testL") { carTestLeft();  webDriving = true;  lastWebCmdMs = millis(); }
  else if (dir == "testR") { carTestRight(); webDriving = true;  lastWebCmdMs = millis(); }
  else                     { carStop(); }
  webServer.send(200, "application/json", "{\"ok\":true}");
}

static void handleApiSpeed() {
  if (webServer.hasArg("drive")) speedDrive = (uint8_t)constrain(webServer.arg("drive").toInt(), 0, 100);
  if (webServer.hasArg("turn"))  speedTurn  = (uint8_t)constrain(webServer.arg("turn").toInt(), 0, 100);
  if (webServer.hasArg("auto"))  speedAuto  = (uint8_t)constrain(webServer.arg("auto").toInt(), 30, 100);
  if (webServer.hasArg("trim"))  driveTrim  = (int8_t)constrain(webServer.arg("trim").toInt(), -40, 40);
  if (webServer.hasArg("flags")) motorFlags = (uint8_t)(webServer.arg("flags").toInt() & 0x07);
  bool saved = (webServer.arg("save") == "1") ? saveConfig() : false;
  if (runMode == MODE_MANUAL && currentDir != "stop") applyCurrentDirection();
  webServer.send(200, "application/json", "{\"ok\":true,\"saved\":" + String(saved ? "true" : "false") + "}");
}

static void handleApiSave() {
  String ssid = webServer.arg("ssid"), pass = webServer.arg("pass"), key = webServer.arg("key");
  bool keepPass = (webServer.arg("keepPass") == "1");
  ssid.trim(); key.trim();
  if (!ssid.length() || ssid.length() >= sizeof(cfg.wifiSsid)) { webServer.send(400, "application/json; charset=utf-8", "{\"ok\":false,\"msg\":\"Wi-Fi 名称无效\"}"); return; }
  if (key.length() > 0 && key.length() != 12) { webServer.send(400, "application/json; charset=utf-8", "{\"ok\":false,\"msg\":\"秘钥必须为 12 位或留空\"}"); return; }
  bool sameSsid = (ssid == String(cfg.wifiSsid));
  memset(cfg.wifiSsid, 0, sizeof(cfg.wifiSsid)); strncpy(cfg.wifiSsid, ssid.c_str(), sizeof(cfg.wifiSsid) - 1);
  if (!(keepPass && sameSsid)) { memset(cfg.wifiPass, 0, sizeof(cfg.wifiPass)); strncpy(cfg.wifiPass, pass.c_str(), sizeof(cfg.wifiPass) - 1); }
  memset(cfg.blinkerKey, 0, sizeof(cfg.blinkerKey)); if (key.length() == 12) strncpy(cfg.blinkerKey, key.c_str(), sizeof(cfg.blinkerKey) - 1);
  cfg.configured = 1;
  saveConfig();
  webServer.send(200, "application/json", "{\"ok\":true}");
  scheduleRestart(1200);
}

static void handleApiAp()    { setRunMode(MODE_MANUAL); cfg.configured = 0; saveConfig(); webServer.send(200, "application/json", "{\"ok\":true}"); scheduleRestart(900); }
static void handleApiReset() { setRunMode(MODE_MANUAL); wipeSdkWifiCredentials(); resetConfigStruct(cfg); saveConfig(); webServer.send(200, "application/json", "{\"ok\":true}"); scheduleRestart(900); }

static void setupWebServerRoutes() {
  webServer.on("/",                    HTTP_GET,  handleRoot);
  webServer.on("/api/status",          HTTP_GET,  handleApiStatus);
  webServer.on("/api/mode",            HTTP_GET,  handleApiMode);
  webServer.on("/api/sensors",         HTTP_POST, handleApiSensors);
  webServer.on("/api/scan",            HTTP_GET,  handleApiScan);
  webServer.on("/api/move",            HTTP_GET,  handleApiMove);
  webServer.on("/api/speed",           HTTP_GET,  handleApiSpeed);
  webServer.on("/api/save",            HTTP_POST, handleApiSave);
  webServer.on("/api/ap",              HTTP_POST, handleApiAp);
  webServer.on("/api/reset",           HTTP_POST, handleApiReset);
  webServer.on("/generate_204",        HTTP_GET,  handleCaptivePortal);
  webServer.on("/gen_204",             HTTP_GET,  handleCaptivePortal);
  webServer.on("/hotspot-detect.html", HTTP_GET,  handleCaptivePortal);
  webServer.on("/canonical.html",      HTTP_GET,  handleCaptivePortal);
  webServer.on("/ncsi.txt",            HTTP_GET,  handleCaptivePortal);
  webServer.on("/connecttest.txt",     HTTP_GET,  handleCaptivePortal);
  webServer.on("/fwlink",              HTTP_GET,  handleCaptivePortal);
  webServer.onNotFound(handleCaptivePortal);
  webServer.begin();
}

static void startApConfigMode() {
  apMode = true; blinkerEnabled = false; carStop();
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP_STA);
  WiFi.disconnect();
  delay(100);
  IPAddress apIP(192, 168, 4, 1), netMsk(255, 255, 255, 0);
  WiFi.softAPConfig(apIP, apIP, netMsk);
  WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4);
  delay(150);
  dnsServer.setErrorReplyCode(DNSReplyCode::NoError);
  dnsServer.start(53, "*", apIP);
  setupWebServerRoutes();
  Serial.println(F("============================================"));
  Serial.println(F("【热点配网 & 五路循迹/避障直连模式已就绪】"));
  Serial.print(F("  热点名称: ")); Serial.println(AP_SSID);
  Serial.print(F("  热点密码: ")); Serial.println(AP_PASS);
  Serial.print(F("  管理地址: http://")); Serial.println(WiFi.softAPIP());
  Serial.println(F("============================================"));
}

static bool connectSavedWifi() {
  Serial.print(F("[WIFI] 正在连接: ")); Serial.println(cfg.wifiSsid);
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.hostname("SmartCar-ESP8266");
  if (strlen(cfg.wifiPass) > 0) WiFi.begin(cfg.wifiSsid, cfg.wifiPass);
  else                          WiFi.begin(cfg.wifiSsid);
  unsigned long st = millis();
  while (WiFi.status() != WL_CONNECTED) {
    checkFlashButton();
    if (millis() - st >= WIFI_BOOT_TIMEOUT_MS) return false;
    delay(100);
  }
  Serial.print(F("[WIFI] 连接成功 IP: ")); Serial.println(WiFi.localIP());
  return true;
}

// ===================== setup() & loop() =====================
void setup() {
  motorPinsInit();
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println(F("============================================"));
  Serial.println(F("  ESP8266 智能车 · 五路循迹+超声波避障+双控版"));
  Serial.print(F("  固件构建时间: ")); Serial.println(BUILD_STAMP);
  Serial.println(F("============================================"));

  bool hasValidSameBuildCfg = loadOrInitConfig();
  sensorPinsInit();

  // 开机自检打印 5 路循迹与 D3/D8 超声波实测数据
  readAllIR();
  float d1 = readUltrasonicCm(); delay(30);
  float d2 = readUltrasonicCm();
  lastDistCm = (d2 < 900.0f) ? d2 : d1;
  Serial.printf("[SELF-TEST] 5路红外 raw=[L1(D5)=%d, L2(D6)=%d, M3(D7)=%d, R4(A0)=%d, R5(D9)=%d] | black=%d%d%d%d%d\n",
                irRaw[0], irRaw[1], irRaw[2], irRaw[3], irRaw[4],
                irBlack[0], irBlack[1], irBlack[2], irBlack[3], irBlack[4]);
  Serial.printf("[SELF-TEST] 超声波(TRIG=D3, ECHO=D8): d1=%.1f cm, d2=%.1f cm\n", d1, d2);

  bool rtcForceAp = consumeRtcForceApFlag();
  if (!hasValidSameBuildCfg || rtcForceAp || cfg.configured != 1 || cfg.wifiSsid[0] == '\0') {
    startApConfigMode();
    return;
  }
  if (!connectSavedWifi()) {
    startApConfigMode();
    return;
  }

  apMode = false;
  if (strlen(cfg.blinkerKey) == 12) {
    blinkerEnabled = true;
    BLINKER_DEBUG.stream(Serial);
    Button1.attach(button1_callback); Button2.attach(button2_callback);
    Button3.attach(button3_callback); Button4.attach(button4_callback);
    Button5.attach(button5_callback); ButtonReconfig.attach(buttonReconfig_callback);
    ButtonModeMan.attach(buttonModeMan_callback); ButtonModeTrk.attach(buttonModeTrk_callback);
    ButtonModeObs.attach(buttonModeObs_callback); ButtonModeAuto.attach(buttonModeAuto_callback);
    Slider1.attach(slider1_callback); Slider2.attach(slider2_callback);
    Slider3.attach(slider3_callback); Slider4.attach(slider4_callback);
    Blinker.attachData(blinkerDataRead);
    Blinker.begin(cfg.blinkerKey, cfg.wifiSsid, cfg.wifiPass);
    unsigned long waitB = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - waitB < 8000UL) { checkFlashButton(); delay(100); }
  } else {
    blinkerEnabled = false;
    if (MDNS.begin("smartcar")) { MDNS.addService("http", "tcp", 80); mdnsCustomStarted = true; }
  }
  setupWebServerRoutes();
  Serial.print(F("【局域网控制台地址】 http://")); Serial.println(WiFi.localIP());
}

void loop() {
  checkFlashButton();

  if (pendingRestart && (long)(millis() - pendingRestartMs) >= 0) {
    carStop(); delay(100); ESP.restart();
  }

  if (runMode == MODE_MANUAL && webDriving && (millis() - lastWebCmdMs > WEB_DEADMAN_MS)) {
    carStop();
  }

  webServer.handleClient();
  if (apMode) dnsServer.processNextRequest();

  unsigned long now = millis();
  if (now - lastTaskMs >= 30UL) { // ~33Hz 稳定循迹/避障控制周期（比 60ms 更顺滑且不阻塞 Wi-Fi）
    lastTaskMs = now;
    readAllIR();

    if (runMode == MODE_MANUAL) {
      if (now - lastManualSonarMs >= 300UL) {
        lastManualSonarMs = now;
        lastDistCm = readUltrasonicCm();
      }
    } else if (runMode == MODE_TRACK) {
      stepLineFollow5IR();
    } else if (runMode == MODE_AVOID) {
      stepObstacleTask(false);
    } else if (runMode == MODE_AUTO) {
      stepObstacleTask(true);
    }
  }

  if (apMode) { yield(); return; }

  if (WiFi.status() != WL_CONNECTED) {
    if (runMode == MODE_MANUAL && currentDir != "stop") carStop();
    if (wifiDisconnectedMs == 0) wifiDisconnectedMs = now;
    else if (now - wifiDisconnectedMs >= WIFI_LOST_FALLBACK_MS) {
      carStop(); setRtcForceApFlag(); delay(200); ESP.restart();
    }
    yield(); return;
  } else {
    wifiDisconnectedMs = 0;
  }

  if (blinkerEnabled) {
    Blinker.run();
    if (now - lastBlinkerCheckMs >= 2000UL) { lastBlinkerCheckMs = now; blinkerOnlineCache = Blinker.connected(); }
  } else if (mdnsCustomStarted) {
    MDNS.update();
  }
}
