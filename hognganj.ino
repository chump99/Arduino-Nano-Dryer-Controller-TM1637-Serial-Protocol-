/*
 * Arduino Nano 烘干机控制器（底层 TM1637 段码驱动）
 *
 * 引脚：
 * TM1637 CLK = D9
 * TM1637 DIO = D10
 * 温度档位键 = D2
 * 时间增加键 = D3
 * 时间减少键 = D4
 * 启动/停止键 = D5
 *
 * 硬件串口（9600/8N1，只发送）：
 *   TX = D1 → 烘干机 RX
 *   RX = D0 → 烘干机 TX（代码不读取）
 *
 * 注意：上传代码前请用开关断开 D0/D1 与烘干机的连线，
 *       上传完成后接通并按一下复位键。
 *       代码中不要用 Serial.print 打印调试信息，否则会污染数据包。
 *
 * 温度档位循环：0→1→2→3→0→1→2→3…（可回到待机 0）
 *
 * 心跳时序：每 7 秒一轮，t=0 心跳包1、t=1s 心跳包2、t=7s 下一轮。
 * 命令包（启动/停止）发送后，心跳暂停 200ms 再重新开始周期，
 * 避免命令包与心跳包1 在串口上连成一串。
 */

#include <Arduino.h>

// ==================== 引脚 ====================
#define PIN_CLK 9
#define PIN_DIO 10

#define BTN_TEMP_PIN       2
#define BTN_TIME_UP_PIN    3
#define BTN_TIME_DOWN_PIN  4
#define BTN_START_STOP_PIN 5

// ==================== TM1637 段码 ====================
const uint8_t SEG_DIGIT[10] = {
  0x3F, 0x06, 0x5B, 0x4F, 0x66,
  0x6D, 0x7D, 0x07, 0x7F, 0x6F
};
const uint8_t SEG_DASH  = 0x40;  // 横杠
const uint8_t SEG_COLON = 0x80;  // 冒号（挂第 2 位 bit7）

// ==================== TM1637 底层协议 ====================
void tmStart() {
  digitalWrite(PIN_DIO, HIGH);
  digitalWrite(PIN_CLK, HIGH);
  delayMicroseconds(2);
  digitalWrite(PIN_DIO, LOW);
  delayMicroseconds(2);
}

void tmStop() {
  digitalWrite(PIN_CLK, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_DIO, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_CLK, HIGH);
  delayMicroseconds(2);
  digitalWrite(PIN_DIO, HIGH);
  delayMicroseconds(2);
}

void tmWriteByte(uint8_t data) {
  for (uint8_t i = 0; i < 8; i++) {
    digitalWrite(PIN_CLK, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_DIO, (data & 0x01) ? HIGH : LOW);
    delayMicroseconds(2);
    data >>= 1;
    digitalWrite(PIN_CLK, HIGH);
    delayMicroseconds(2);
  }
  // ACK 位
  digitalWrite(PIN_CLK, LOW);
  delayMicroseconds(2);
  pinMode(PIN_DIO, INPUT);
  delayMicroseconds(2);
  digitalWrite(PIN_CLK, HIGH);
  delayMicroseconds(2);
  pinMode(PIN_DIO, OUTPUT);
  digitalWrite(PIN_CLK, LOW);
  delayMicroseconds(2);
}

void tmBrightness(uint8_t level) {
  if (level > 7) level = 7;
  tmStart();
  tmWriteByte(0x88 | level);   // 显示开 + 亮度
  tmStop();
}

void tmClear() {
  tmStart();
  tmWriteByte(0x40);           // 自动地址增加
  tmStop();
  tmStart();
  tmWriteByte(0xC0);           // 起始地址
  for (uint8_t i = 0; i < 4; i++) tmWriteByte(0x00);
  tmStop();
}

void tmWrite4(uint8_t s0, uint8_t s1, uint8_t s2, uint8_t s3) {
  tmStart();
  tmWriteByte(0x40);
  tmStop();
  tmStart();
  tmWriteByte(0xC0);
  tmWriteByte(s0);
  tmWriteByte(s1);
  tmWriteByte(s2);
  tmWriteByte(s3);
  tmStop();
}

// 显示 X-YY，colonOn 控制横杠后的冒号
void showData(uint8_t level, uint8_t minutes, bool colonOn) {
  uint8_t tens = minutes / 10;
  uint8_t ones = minutes % 10;
  uint8_t seg1 = SEG_DASH | (colonOn ? SEG_COLON : 0x00);
  tmWrite4(SEG_DIGIT[level], seg1, SEG_DIGIT[tens], SEG_DIGIT[ones]);
}

// ==================== 数据包 ====================
const uint8_t STOP_PACKET[] = {
  0xFF, 0xFF, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x01, 0x4D, 0x0D, 0x32, 0x30, 0x67, 0x74, 0x30, 0x31, 0x09
};

const uint8_t HEARTBEAT_PACKET_1[] = {
  0xFF, 0xFF, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x73, 0x7B
};

const uint8_t HEARTBEAT_PACKET_2[] = {
  0xFF, 0xFF, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x01, 0x4D, 0x01, 0x59
};

const size_t STARTUP_PACKET_LEN = 27;

// 低温档：索引 0~8 对应 10~90 分钟
const uint8_t LOW_PACKETS[9][27] = {
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x01,0x00,0x0A,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0x88},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x01,0x00,0x14,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0x92},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x01,0x00,0x1E,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0x9C},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x01,0x00,0x28,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xA6},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x01,0x00,0x32,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xB0},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x01,0x00,0x3C,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xBA},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x01,0x00,0x46,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xC4},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x01,0x00,0x50,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xCE},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x01,0x00,0x5A,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xD8}
};

// 中温档
const uint8_t MEDIUM_PACKETS[9][27] = {
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x03,0x00,0x0A,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0x8A},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x03,0x00,0x14,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0x94},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x03,0x00,0x1E,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0x9E},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x03,0x00,0x28,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xA8},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x03,0x00,0x32,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xB2},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x03,0x00,0x3C,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xBC},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x03,0x00,0x46,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xC6},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x03,0x00,0x50,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xD0},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x03,0x00,0x5A,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xDA}
};

// 高温档
const uint8_t HIGH_PACKETS[9][27] = {
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x02,0x00,0x0A,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0x89},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x02,0x00,0x14,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0x93},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x02,0x00,0x1E,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0x9D},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x02,0x00,0x28,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xA7},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x02,0x00,0x32,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xB1},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x02,0x00,0x3C,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xBB},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x02,0x00,0x46,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xC5},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x02,0x00,0x50,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xCF},
  {0xFF,0xFF,0x18,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,0x01,0x00,0x02,0x00,0x5A,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x03,0xD9}
};

// ==================== 状态机 ====================
enum State { STATE_IDLE = 0, STATE_RUNNING = 1 };
State state = STATE_IDLE;

// ==================== 业务变量 ====================
uint8_t temperatureLevel = 0;   // 0=待机 1=低温 2=中温 3=高温
uint8_t setMinutes = 0;         // 设定时间 0~90，步进 10
uint8_t remainingMinutes = 0;   // 运行剩余分钟

uint32_t lastCountdownMs = 0;
uint32_t lastBlinkMs = 0;
bool colonBlinkOn = false;

uint8_t lastDisplayLevel = 255;
uint8_t lastDisplayMinutes = 255;
State lastDisplayState = (State)255;

// 心跳状态
const uint32_t HEARTBEAT_RESUME_DELAY_MS = 200;  // 命令包后心跳延迟恢复时间
uint32_t heartbeatBaseMs = 0;
uint32_t heartbeatResumeAtMs = 0;                // 心跳恢复时刻
bool heartbeat1Sent = false;
bool heartbeat2Sent = false;
bool heartbeatPaused = false;

// ==================== 按键消抖 ====================
struct Button {
  uint8_t pin;
  bool stablePressed;
  bool lastReading;
  uint32_t lastChangeMs;
};

Button btnTemp      = {BTN_TEMP_PIN,       false, false, 0};
Button btnTimeUp    = {BTN_TIME_UP_PIN,    false, false, 0};
Button btnTimeDown  = {BTN_TIME_DOWN_PIN,  false, false, 0};
Button btnStartStop = {BTN_START_STOP_PIN, false, false, 0};

const uint32_t DEBOUNCE_MS = 30;

// ==================== 函数声明 ====================
bool scanButton(Button &btn, uint32_t nowMs);
const uint8_t* getStartupPacket(uint8_t level, uint8_t minutes);
void sendStartupPacket(uint8_t level, uint8_t minutes);
void stopAndReset(bool sendStopPacket);
void handleStartStop();
void resetHeartbeat();
void pauseHeartbeatAfterCommand();
void handleHeartbeat();
void handleCountdown();
void handleBlink();
void updateDisplayIfNeeded();
void renderDisplay(uint8_t minutesToShow);

// ==================== setup ====================
void setup() {
  // 硬件串口 9600/8N1，用于和烘干机通信
  Serial.begin(9600);

  pinMode(BTN_TEMP_PIN, INPUT_PULLUP);
  pinMode(BTN_TIME_UP_PIN, INPUT_PULLUP);
  pinMode(BTN_TIME_DOWN_PIN, INPUT_PULLUP);
  pinMode(BTN_START_STOP_PIN, INPUT_PULLUP);

  pinMode(PIN_CLK, OUTPUT);
  pinMode(PIN_DIO, OUTPUT);
  digitalWrite(PIN_CLK, HIGH);
  digitalWrite(PIN_DIO, HIGH);
  delay(50);

  // 初始化按键稳定状态，避免上电误触发
  uint32_t now = millis();
  btnTemp.lastReading      = (digitalRead(BTN_TEMP_PIN) == LOW);
  btnTimeUp.lastReading    = (digitalRead(BTN_TIME_UP_PIN) == LOW);
  btnTimeDown.lastReading  = (digitalRead(BTN_TIME_DOWN_PIN) == LOW);
  btnStartStop.lastReading = (digitalRead(BTN_START_STOP_PIN) == LOW);
  btnTemp.stablePressed      = btnTemp.lastReading;
  btnTimeUp.stablePressed    = btnTimeUp.lastReading;
  btnTimeDown.stablePressed  = btnTimeDown.lastReading;
  btnStartStop.stablePressed = btnStartStop.lastReading;
  btnTemp.lastChangeMs      = now;
  btnTimeUp.lastChangeMs    = now;
  btnTimeDown.lastChangeMs  = now;
  btnStartStop.lastChangeMs = now;

  tmBrightness(7);
  tmClear();

  // 上电待机
  state = STATE_IDLE;
  temperatureLevel = 0;
  setMinutes = 0;
  remainingMinutes = 0;
  colonBlinkOn = false;

  lastDisplayLevel = 255;
  lastDisplayMinutes = 255;
  lastDisplayState = (State)255;
  renderDisplay(setMinutes);   // 0-00 无冒号

  // 上电后发送 5 个关机包，每个包之间间隔 1 秒
  for (uint8_t i = 0; i < 5; i++) {
    Serial.write(STOP_PACKET, sizeof(STOP_PACKET));
    Serial.flush();
    if (i < 4) delay(1000);
  }

  resetHeartbeat();            // 上电后心跳立即开始
}

// ==================== loop ====================
void loop() {
  uint32_t now = millis();

  bool tempPressed      = scanButton(btnTemp, now);
  bool timeUpPressed    = scanButton(btnTimeUp, now);
  bool timeDownPressed  = scanButton(btnTimeDown, now);
  bool startStopPressed = scanButton(btnStartStop, now);

  // 温度档位键：仅待机，0→1→2→3→0→1→2→3…（可回到待机 0）
  if (tempPressed && state == STATE_IDLE) {
    if (temperatureLevel >= 3) {
      temperatureLevel = 0;   // 3 → 0（待机）
    } else {
      temperatureLevel++;     // 0→1、1→2、2→3
    }
    updateDisplayIfNeeded();
  }

  // 时间 +10：仅待机，上限 90
  if (timeUpPressed && state == STATE_IDLE) {
    if (setMinutes <= 80) setMinutes += 10;
    updateDisplayIfNeeded();
  }

  // 时间 -10：仅待机，下限 00
  if (timeDownPressed && state == STATE_IDLE) {
    if (setMinutes >= 10) setMinutes -= 10;
    updateDisplayIfNeeded();
  }

  // 启动/停止
  if (startStopPressed) handleStartStop();

  handleHeartbeat();
  handleCountdown();
  handleBlink();
  updateDisplayIfNeeded();
}

// ==================== 按键消抖（按下边沿只触发一次） ====================
bool scanButton(Button &btn, uint32_t nowMs) {
  bool rawPressed = (digitalRead(btn.pin) == LOW);

  if (rawPressed != btn.lastReading) {
    btn.lastReading = rawPressed;
    btn.lastChangeMs = nowMs;
  }

  if ((nowMs - btn.lastChangeMs) >= DEBOUNCE_MS) {
    if (rawPressed != btn.stablePressed) {
      btn.stablePressed = rawPressed;
      if (btn.stablePressed) return true;   // 稳定按下的边沿
    }
  }
  return false;
}

// ==================== 启动/停止 ====================
void handleStartStop() {
  if (state == STATE_IDLE) {
    // 待机启动条件：档位 1/2/3 且设定时间 > 0
    if (temperatureLevel >= 1 && temperatureLevel <= 3 && setMinutes > 0) {
      sendStartupPacket(temperatureLevel, setMinutes);
      state = STATE_RUNNING;
      remainingMinutes = setMinutes;
      lastCountdownMs = millis();
      lastBlinkMs = millis();
      colonBlinkOn = true;         // 启动瞬间冒号亮
      updateDisplayIfNeeded();     // 状态变化触发重绘
    } else {
      // 待机或不满足启动条件时也发送关机包（包括 0-00）
      stopAndReset(true);
    }
  } else {
    stopAndReset(true);
  }
}

const uint8_t* getStartupPacket(uint8_t level, uint8_t minutes) {
  if (minutes < 10 || minutes > 90 || (minutes % 10) != 0) return nullptr;
  uint8_t idx = (minutes / 10) - 1;
  if (level == 1) return LOW_PACKETS[idx];
  if (level == 2) return MEDIUM_PACKETS[idx];
  if (level == 3) return HIGH_PACKETS[idx];
  return nullptr;
}

void sendStartupPacket(uint8_t level, uint8_t minutes) {
  const uint8_t* packet = getStartupPacket(level, minutes);
  if (packet == nullptr) return;

  // 先暂停心跳，避免命令包与心跳交错
  heartbeatPaused = true;

  Serial.write(packet, STARTUP_PACKET_LEN);
  Serial.flush();                       // 等待命令包完全发出

  // 命令包已完整发出，安排心跳延迟恢复（不与命令包连发）
  pauseHeartbeatAfterCommand();
}

void stopAndReset(bool sendStopPacket) {
  if (sendStopPacket) {
    heartbeatPaused = true;

    Serial.write(STOP_PACKET, sizeof(STOP_PACKET));
    Serial.flush();

    pauseHeartbeatAfterCommand();
  }

  state = STATE_IDLE;
  temperatureLevel = 0;
  setMinutes = 0;
  remainingMinutes = 0;
  colonBlinkOn = false;
  updateDisplayIfNeeded();      // 触发重绘 0-00 无冒号
}

// ==================== 心跳 ====================
// 正常启动心跳周期：t=0 心跳1，t=1s 心跳2，t=7s 下一轮
void resetHeartbeat() {
  heartbeatBaseMs = millis();
  heartbeat1Sent = false;
  heartbeat2Sent = false;
  heartbeatPaused = false;
}

// 命令包发送后调用：心跳暂停，在指定延时后自动恢复并重新计时
void pauseHeartbeatAfterCommand() {
  heartbeatPaused = true;
  heartbeatResumeAtMs = millis() + HEARTBEAT_RESUME_DELAY_MS;
}

void handleHeartbeat() {
  uint32_t now = millis();

  // 心跳暂停中：等到恢复时刻才继续
  if (heartbeatPaused) {
    // 用有符号差兼容 millis() 回绕
    if ((int32_t)(now - heartbeatResumeAtMs) < 0) {
      return;
    }
    // 恢复：从此刻起重新开始心跳周期
    heartbeatPaused = false;
    heartbeatBaseMs = now;
    heartbeat1Sent = false;
    heartbeat2Sent = false;
  }

  uint32_t elapsed = now - heartbeatBaseMs;

  // t=0s：心跳包 1
  if (!heartbeat1Sent) {
    Serial.write(HEARTBEAT_PACKET_1, sizeof(HEARTBEAT_PACKET_1));
    heartbeat1Sent = true;
  }

  // t=1s：心跳包 2
  if (elapsed >= 1000UL && !heartbeat2Sent) {
    Serial.write(HEARTBEAT_PACKET_2, sizeof(HEARTBEAT_PACKET_2));
    heartbeat2Sent = true;
  }

  // t=7s：开始下一轮，立即发送下一轮心跳包 1
  if (elapsed >= 7000UL) {
    heartbeatBaseMs += 7000UL;
    heartbeat1Sent = false;
    heartbeat2Sent = false;
    Serial.write(HEARTBEAT_PACKET_1, sizeof(HEARTBEAT_PACKET_1));
    heartbeat1Sent = true;
  }
}

// ==================== 倒计时 ====================
void handleCountdown() {
  if (state != STATE_RUNNING) return;

  uint32_t now = millis();
  if ((now - lastCountdownMs) >= 60000UL) {
    lastCountdownMs += 60000UL;
    if (remainingMinutes > 0) {
      remainingMinutes--;
      if (remainingMinutes == 0) stopAndReset(true);   // 到 00 自动停止
      else updateDisplayIfNeeded();
    }
  }
}

// ==================== 冒号闪烁 ====================
void handleBlink() {
  if (state == STATE_RUNNING) {
    uint32_t now = millis();
    if ((now - lastBlinkMs) >= 500UL) {
      lastBlinkMs = now;
      colonBlinkOn = !colonBlinkOn;
      renderDisplay(remainingMinutes);   // 冒号翻转，重绘
    }
  } else if (colonBlinkOn) {
    colonBlinkOn = false;
    renderDisplay(setMinutes);
  }
}

// ==================== 显示 ====================
void updateDisplayIfNeeded() {
  uint8_t minutesToShow = (state == STATE_RUNNING) ? remainingMinutes : setMinutes;
  if (temperatureLevel != lastDisplayLevel ||
      minutesToShow != lastDisplayMinutes ||
      state != lastDisplayState) {
    renderDisplay(minutesToShow);
  }
}

// 布局：第 1 位档位，第 2 位横杠（运行时可叠加冒号），第 3/4 位分钟
void renderDisplay(uint8_t minutesToShow) {
  bool colonOn = (state == STATE_RUNNING) ? colonBlinkOn : false;
  showData(temperatureLevel, minutesToShow, colonOn);

  lastDisplayLevel = temperatureLevel;
  lastDisplayMinutes = minutesToShow;
  lastDisplayState = state;
}
