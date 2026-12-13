// =====================================================================
// net.h —— Wi-Fi（非阻塞连接、断线重连、备用热点）和 HTTP 接口
//
// HTTP 路由与原版 App 兼容：POST /reset /mode /motion /params /direction，
// 参数名、范围、返回文字都与原版相同。另加 POST /relax、POST /hold、GET /status、GET /。
// 回调运行在异步 TCP 上下文里：只做检查并写命令区，不碰 I2C、不 delay。
// =====================================================================
#pragma once
#include <Arduino.h>

void netBegin();
void netService();               // loop 里调用：连接状态机（断网 WIFI_AP_FALLBACK_MS 时停下动作、开备用热点）
bool netStaConnected();
bool netApActive();
const char* netModeName();       // "sta" / "sta+ap" / "ap" / "connecting"
void netPrintAddress(Print& out);
