// =====================================================================
// status.h —— 诊断：复位原因、防重启循环、节拍耗时统计、状态输出（串口 / GET /status）
// =====================================================================
#pragma once
#include <Arduino.h>

struct TickStats {
  uint32_t count = 0;
  uint32_t lastUs = 0;        // 上一拍：算目标 + 限速 + I2C 写入
  uint32_t maxUs = 0;         // 开机以来最大
  uint32_t winMaxUs = 0;      // 当前 10 s 窗口里的最大
  uint32_t prevWinMaxUs = 0;  // 上一个 10 s 窗口里的最大
  uint32_t overruns = 0;      // 一拍的耗时超过节拍周期的次数
  uint32_t late = 0;          // 节拍落后超过一个周期、重新对齐的次数
  uint32_t stalls = 0;        // 两拍之间超过 1.5 拍（主循环卡住过）的次数：限速器从静止重新起步
  float avgUs = 0.0f;
  uint32_t winStartMs = 0;
};
extern TickStats g_tick;

void diagBegin();                 // setup() 一开头调用：记下复位原因、更新重启计数
void diagService();               // loop 里调用
void diagRecordTick(uint32_t durUs);
bool diagAutoHoldAllowed();       // 防重启循环：false = 这次开机不自动使能舵机
const char* diagResetReason();
uint32_t diagBootCount();         // 连续"不稳定"启动的次数（含这一次）

void printStatusJson(Print& out);
void printStatusText(Print& out);
void printServoList(Print& out);
