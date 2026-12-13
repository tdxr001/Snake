// =====================================================================
// console.h —— 串口日志缓冲 + 串口命令行（115200 baud）
//
// Log.print/println/printf_P 只往环形缓冲里写；loop() 里按串口 FIFO 的空位
// 一点一点发出去，长输出（status、list）不会卡住控制节拍。缓冲满了就丢弃并计数。
// =====================================================================
#pragma once
#include <Arduino.h>
#include "config.h"

class LogBuffer : public Print {
 public:
  using Print::write;
  size_t write(uint8_t c) override;
  size_t write(const uint8_t* buf, size_t n) override;
  int availableForWrite() override;
  void service();          // loop 里调用：非阻塞地发往串口
  void flushBlocking();    // 重启前用：全部发完
  uint32_t dropped() const { return dropped_; }

 private:
  char buf_[LOG_BUF_SIZE];
  uint16_t head_ = 0;      // 下一个写入位置
  uint16_t tail_ = 0;      // 下一个发送位置
  uint32_t dropped_ = 0;
  uint32_t reportedDropped_ = 0;
};

extern LogBuffer Log;

void consoleBegin();
void consoleService();     // 读串口命令（非阻塞），一行一条
