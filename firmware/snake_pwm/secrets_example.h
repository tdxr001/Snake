// =====================================================================
// secrets_example.h —— Wi-Fi 账号模板
//
// 复制一份改名为 secrets.h（同一个文件夹），填上自己的路由器 SSID 和密码。
// secrets.h 是每台机器自己的文件，已写进 .gitignore，不进 git。
// 没有 secrets.h 时固件用本文件编译；SSID 还是 "your-ssid" 时不连路由器，
// 开机直接开备用热点 snake-setup（地址 192.168.4.1）。
// =====================================================================
#pragma once

#define WIFI_SSID     "your-ssid"
#define WIFI_PASSWORD "your-password"

// 备用热点 snake-setup 的密码：至少 8 个字符（WPA2 要求）。
// 留空 "" 则热点不加密（不建议）。
#define AP_PASSWORD   "snake-setup-1234"
