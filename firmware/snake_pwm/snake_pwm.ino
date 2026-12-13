// =====================================================================
// snake_pwm —— 12 节轮式蛇形机器人固件（MECA-SNAKE/flipper-snake 复刻）
//
// 硬件：NodeMCU V3（ESP8266）+ PCA9685 16 路舵机板 + 12 个 TBSK20 PWM 舵机，
//       UBEC 6.0 V 从空闲通道的排针给 V+ 母线进电（见 config.h）。
// 与原版 App 的 HTTP 接口完全兼容；运动部分改成非阻塞、按时间计算，
// 输出级加了标定、限速限加速度、渐变和依次上电，压低电流尖峰。
//
// 文件：
//   config.h      全部可调参数（通道分配、限速、Wi-Fi 选项……）
//   secrets.h     自己的 Wi-Fi 账号（从 secrets_example.h 复制，不进 git）
//   app_state.*   HTTP/串口 与 控制节拍之间的命令区
//   servo_out.*   PCA9685、标定（EEPROM）、限速器、依次上电、振荡器校准
//   gait.*        动作发生器：蜿蜒、伸缩、尺蠖、回直
//   net.*         Wi-Fi 与 HTTP 路由
//   console.*     串口日志缓冲与命令行
//   status.*      复位原因、防重启循环、节拍统计、状态输出
//
// loop() 只做非阻塞的事：串口、Wi-Fi 状态机、PCA 检查，以及固定 50 Hz 的控制节拍
// （算目标 -> 限速 -> 一次写 12 路）。没有超过几毫秒的 delay()。
// =====================================================================
// 用到的库（Arduino 库管理器里装）：Adafruit PWM Servo Driver Library 3.0.3、
// ESP Async WebServer 3.12.1、ESP Async TCP 2.0.0（ESP32Async 版）。
// ESPAsyncWebServer 只在 net.cpp 里包含。
#include <Arduino.h>
#include <EEPROM.h>
#include <ESP8266WiFi.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#include "config.h"
#include "app_state.h"
#include "console.h"
#include "gait.h"
#include "net.h"
#include "servo_out.h"
#include "status.h"

namespace {

constexpr uint32_t TICK_US = 1000000UL / TICK_HZ;
constexpr float TICK_S = 1.0f / (float)TICK_HZ;
constexpr uint32_t STALL_US = TICK_US * 3 / 2;   // 两拍之间超过 1.5 拍算主循环卡住过

uint32_t s_nextTickUs = 0;
uint32_t s_lastTickUs = 0;
uint32_t s_seenRelaxSeq = 0;
uint32_t s_seenHoldSeq = 0;
uint32_t s_seenRelaxCount = 0;
float s_targets[N_SERVOS] = {};

// relax / hold 请求（来自 HTTP 或串口）在 loop 里立刻执行，不等下一拍
void handleOutputRequests() {
  const uint32_t rq = g_cmd.relaxSeq;
  if (rq != s_seenRelaxSeq) {
    s_seenRelaxSeq = rq;
    servoOut.relaxAll();
    Log.println(F("relaxed: all servo channels full-off ('hold' re-enables them one at a time)"));
  }
  // 任何原因的放松（relax、oscmeasure、PCA 复位/失联）都让动作停下，姿态清零
  const uint32_t rc = servoOut.relaxCount();
  if (rc != s_seenRelaxCount) {
    s_seenRelaxCount = rc;
    g_cmd.running = false;
    gait.onRelax();
  }
  const uint32_t hq = g_cmd.holdSeq;
  if (hq != s_seenHoldSeq) {
    s_seenHoldSeq = hq;
    servoOut.startStagger(0);
  }
}

// 固定频率的控制节拍：按 micros() 对齐，落后超过一个周期就重新对齐（不补拍）
void controlTick() {
  const uint32_t now = micros();
  if ((int32_t)(now - s_nextTickUs) < 0) return;
  const uint32_t elapsed = now - s_lastTickUs;
  s_lastTickUs = now;
  s_nextTickUs += TICK_US;
  if ((int32_t)(now - s_nextTickUs) >= (int32_t)TICK_US) {
    s_nextTickUs = now + TICK_US;
    ++g_tick.late;
  }

  // 动作和限速器按真实经过的时间推进（最多 1.5 拍）。
  // 超过 1.5 拍说明主循环卡住过（开关热点时的 WiFi.mode()、写 flash、PCA 重新初始化……）。
  // 当作一次停顿：限速器速度清零、从上一拍的位置重新起步，动作只往前走一拍。
  // 超过 2 拍时 PCA 至少把上一拍的脉宽重复输出了一个周期，舵机确实停过，恢复时加速度不超过 MAX_DEG_PER_S2。
  // 1.5–2 拍时要看 PCA 周期和节拍的相位，舵机不一定停过；没停过时从静止起步就是一次急减速（见 README 10.1）。
  // 节拍也重新对齐：否则下一拍紧跟着来，两拍落进 PCA 的同一个 PWM 周期
  float dt = (float)elapsed * 1e-6f;
  if (elapsed > STALL_US) {
    s_nextTickUs = now + TICK_US;
    ++g_tick.stalls;
    if (servoOut.anyEnabled()) {
      Log.printf_P(PSTR("loop stalled %lu ms: servos held their last pulse, restarting from rest\n"),
                   (unsigned long)(elapsed / 1000));
    }
    servoOut.onStall();
    dt = TICK_S;
  }

  servoOut.serviceStagger();
  float vmax = POSE_DEG_PER_S;
  gait.step(dt, s_targets, vmax);
  servoOut.update(s_targets, dt, vmax);
  diagRecordTick(micros() - now);
}

}  // namespace

void setup() {
#if OE_PIN >= 0
  pinMode(OE_PIN, OUTPUT);
  digitalWrite(OE_PIN, HIGH);   // 先关掉 PCA 的全部输出
#endif
  Serial.begin(SERIAL_BAUD);
  Log.printf_P(PSTR("\n\n===== %s %s =====\n"), FW_NAME, FW_VERSION);
  diagBegin();                  // 复位原因（诊断掉电）、防重启循环计数
  cmdInit();
  consoleBegin();

  servoOut.begin();             // I2C 400 kHz，16 路全关，PCA 初始化，读 EEPROM 标定
  s_seenRelaxCount = servoOut.relaxCount();
  gait.begin();
  netBegin();                   // 非阻塞：连接在 loop 里完成

  if (diagAutoHoldAllowed()) {
    servoOut.startStagger(STARTUP_DELAY_MS);   // 舵机一个一个在中位使能
  } else if (!BOOT_AUTO_HOLD) {
    Log.println(F("BOOT_AUTO_HOLD = false: servos stay relaxed until 'hold'"));
  }
  Log.println(F("type 'help' for serial commands"));
  Log.flushBlocking();

  s_lastTickUs = micros();
  s_nextTickUs = s_lastTickUs + TICK_US;
}

void loop() {
  consoleService();
  handleOutputRequests();
  servoOut.service();   // 振荡器测量状态机、每秒检查 PCA 是否复位
  netService();
  controlTick();
  diagService();
  Log.service();        // 只发串口 FIFO 放得下的部分，不阻塞
}
