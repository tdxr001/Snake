// =====================================================================
// app_state.h —— HTTP 回调 / 串口命令与控制节拍之间的共享命令区
//
// HTTP 回调运行在异步 TCP 的上下文里：只做参数检查，然后写下面的 volatile 字段，
// 不碰 I2C、不 delay、不做长时间的事。控制节拍（loop 里）读取这些字段并执行。
// 串口命令也走同一套函数，行为和 App 完全一致。
// =====================================================================
#pragma once
#include <Arduino.h>

// 运动方式。编号与原版 enum 相同；App 发的 /motion 值另有对应（1/0/2）。
enum Motion : uint8_t {
  MOTION_UNDULATED  = 0,
  MOTION_CONCERTINA = 1,
  MOTION_INCHWORM   = 2,
  MOTION_NONE       = 3,
};

// 方向。与原版相同：复位后是 NONE；蜿蜒在 NONE 时按原版公式走"后退"那一支。
enum Direction : uint8_t {
  DIR_FORWARD  = 0,
  DIR_BACKWARD = 1,
  DIR_NONE     = 2,
};

const char* motionName(uint8_t m);
const char* directionName(uint8_t d);

struct CommandBox {
  volatile uint8_t motion;      // Motion
  volatile uint8_t direction;   // Direction
  volatile bool running;        // /mode：1 = 运行，0 = 停
  volatile float amp;           // 振幅（度）20..70
  volatile float freq;          // 频率 0.5..12（周期 = PERIOD_AT_FREQ1_S / freq）
  volatile float wl;            // 波长 0..3
  volatile float offset;        // 偏置（度）-10..10
  volatile float speed;         // 尺蠖速度：每段之间停 1000/speed ms
  volatile uint32_t resetSeq;   // 每次 /reset 0 加 1
  volatile uint32_t relaxSeq;   // 每次 relax 加 1
  volatile uint32_t holdSeq;    // 每次 hold 加 1
  volatile uint32_t httpCount;  // 收到的 HTTP 请求数
};
extern CommandBox g_cmd;

void cmdInit();
void cmdReset();                    // motion = NONE、停止、方向 NONE、参数恢复默认、回直
void cmdSetRunning(bool on);
void cmdSetMotion(uint8_t m);       // 伸缩/尺蠖会强制 FORWARD（同原版）
void cmdSetDirection(uint8_t d);    // 只接受 FORWARD / BACKWARD
bool cmdSetAmp(float v);            // 超出范围返回 false，值不变（同原版：忽略）
bool cmdSetWavelength(float v);
bool cmdSetFrequency(float v);
bool cmdSetSpeed(float v);
bool cmdSetOffset(float v);
void cmdRelax();                    // 急停：所有舵机通道全关（接了 OE 时立刻拉高 OE）
void cmdHold();                     // 依次使能舵机（中位）
