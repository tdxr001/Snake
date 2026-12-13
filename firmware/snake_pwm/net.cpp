#include "net.h"

#include <ESP8266WiFi.h>
#include <ESPAsyncTCP.h>
#include <ESPAsyncWebServer.h>

#include "app_state.h"
#include "config.h"
#include "console.h"
#include "servo_out.h"
#include "status.h"

// secrets.h 是每个人自己的文件（不进 git）；没有它时用模板编译（只开备用热点）
#if __has_include("secrets.h")
#include "secrets.h"
#else
#include "secrets_example.h"
#endif
#ifndef AP_PASSWORD
#define AP_PASSWORD ""
#endif

namespace {

AsyncWebServer server(HTTP_PORT);

bool s_staConfigured = false;
bool s_staWasConnected = false;
bool s_apOn = false;
bool s_staTrying = false;      // 热点开着时：正在尝试连路由器
bool s_modeWaitLogged = false; // "开/关热点推迟到舵机停下" 已经打印过
uint8_t s_apDefers = 0;        // 有人连着热点时，重试路由器已经推迟了几次
uint32_t s_staSinceMs = 0;     // 开始连接 / 断线的时刻
uint32_t s_connectedAtMs = 0;
uint32_t s_nextTryMs = 0;
uint32_t s_tryStartMs = 0;

const char APP_IP[] = "192.168.236.121";   // App.tsx 里写死的地址

// ---------------------------------------------------------------------
// Wi-Fi
// ---------------------------------------------------------------------
void beginSta() {
#if USE_STATIC_IP
  WiFi.config(IPAddress(STATIC_IP[0], STATIC_IP[1], STATIC_IP[2], STATIC_IP[3]),
              IPAddress(STATIC_GW[0], STATIC_GW[1], STATIC_GW[2], STATIC_GW[3]),
              IPAddress(STATIC_MASK[0], STATIC_MASK[1], STATIC_MASK[2], STATIC_MASK[3]),
              IPAddress(STATIC_DNS[0], STATIC_DNS[1], STATIC_DNS[2], STATIC_DNS[3]));
#endif
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

// 开、关热点要切换 Wi-Fi 模式：WiFi.mode() 要等 100 ms 起、最长 1 s，这期间 loop 停住，
// PCA 一直输出上一拍的脉宽，正在动的舵机会急停。所以舵机在动、或动作在跑而且舵机全部使能着（随时会动）时
// 不切换，推迟到停下以后。动作在跑但舵机放松着（Start 之后还没 'hold'）时不推迟：没有东西在动。
// 返回 true = 现在可以切换
bool modeChangeAllowed(const __FlashStringHelper* what) {
  if (!servoOut.anyMoving() && !(g_cmd.running && servoOut.ready())) {
    s_modeWaitLogged = false;
    return true;
  }
  if (!s_modeWaitLogged) {
    s_modeWaitLogged = true;
    Log.print(F("Wi-Fi: "));
    Log.print(what);
    Log.println(F(" postponed until the gait stops and the servos stand still"));
  }
  return false;
}

// 断网保护：路由器断了（或一直没连上）WIFI_AP_FALLBACK_MS、热点也没开时，App 和网页都发不了 Stop。
// 动作还在跑就让它停下（和 Stop 一样）。舵机停稳后 modeChangeAllowed() 放行，热点开起来，网页上有急停
void stopGaitWithoutLink() {
  if (!g_cmd.running) return;
  cmdSetRunning(false);
  Log.println(F("Wi-Fi: no router and no AP, so Stop cannot reach the snake: gait stopped; "
                "the fallback AP opens once the servos stand still"));
}

// 打开备用热点，成功返回 true（调用前先问 modeChangeAllowed()）
bool startAp(const __FlashStringHelper* why) {
  WiFi.mode(s_staConfigured ? WIFI_AP_STA : WIFI_AP);
  const char* pw = AP_PASSWORD;
  bool ok;
  if (strlen(pw) >= 8) {
    ok = WiFi.softAP(AP_SSID, pw);
  } else {
    if (strlen(pw) > 0) Log.println(F("AP_PASSWORD shorter than 8 characters: starting an open AP"));
    ok = WiFi.softAP(AP_SSID);
  }
  s_apOn = ok;
  if (ok) {
    Log.print(F("\n==== fallback AP \"" AP_SSID "\" started ("));
    Log.print(why);
    Log.printf_P(PSTR("): connect to it, then http://%s/status ====\n"), WiFi.softAPIP().toString().c_str());
  } else {
    Log.println(F("fallback AP failed to start"));
  }
  return ok;
}

const __FlashStringHelper* staStatusText(wl_status_t st) {
  switch (st) {
    case WL_NO_SSID_AVAIL:   return F("SSID not found");
    case WL_WRONG_PASSWORD:  return F("wrong password");
    case WL_CONNECT_FAILED:  return F("connect failed");
    case WL_CONNECTION_LOST: return F("connection lost");
    case WL_DISCONNECTED:    return F("not connected");
    case WL_IDLE_STATUS:     return F("idle");
    default:                 return F("not connected");
  }
}

void stopAp() {
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  s_apOn = false;
  Log.println(F("Wi-Fi: router connection stable, fallback AP stopped"));
}

void printConnectedBanner() {
  const String ip = WiFi.localIP().toString();
  Log.printf_P(PSTR("\n==== Wi-Fi connected to \"%s\": IP %s, RSSI %d dBm ====\n"), WiFi.SSID().c_str(), ip.c_str(),
               (int)WiFi.RSSI());
  Log.printf_P(PSTR("==== app/HTTP: http://%s/   status: http://%s/status ====\n"), ip.c_str(), ip.c_str());
  if (ip != APP_IP) {
    Log.printf_P(PSTR("     (App.tsx has http://%s/ hard-coded: change it there, reserve %s in the router, "
                      "or set USE_STATIC_IP in config.h)\n"),
                 APP_IP, APP_IP);
  }
}

// ---------------------------------------------------------------------
// HTTP
// ---------------------------------------------------------------------
// 读 POST 参数。App 用 axios 发 application/x-www-form-urlencoded 的 key=value。
// 旧版 axios 会把 {key: value} 写成 JSON 发出（头仍是 urlencoded），
// 库把它整个存成参数 "body"；这种也认。
bool postValue(AsyncWebServerRequest* req, const char* key, String& out) {
  if (req->hasParam(key, true)) {
    out = req->getParam(key, true)->value();
    return true;
  }
  if (!req->hasParam("body", true)) return false;
  const String& b = req->getParam("body", true)->value();
  if (!b.startsWith("{")) return false;
  const String pat = String('"') + key + '"';
  const int k = b.indexOf(pat);
  if (k < 0) return false;
  const int colon = b.indexOf(':', k + (int)pat.length());
  if (colon < 0) return false;
  int s = colon + 1;
  while (s < (int)b.length() && (b[s] == ' ' || b[s] == '"')) ++s;
  int e = s;
  while (e < (int)b.length() && b[e] != '"' && b[e] != ',' && b[e] != '}') ++e;
  out = b.substring(s, e);
  out.trim();
  return out.length() > 0;
}

void countHttp() {
  g_cmd.httpCount = g_cmd.httpCount + 1;
}

void logHttp(const char* route, const char* key, const String& v) {
  if (LOG_HTTP) Log.printf_P(PSTR("http %s %s=%s\n"), route, key, v.c_str());
}

void sendText(AsyncWebServerRequest* req, int code, const char* body) {
  req->send(code, "text/html", body);   // 原版用 text/html
}

// 数值参数：先按小数读（App 发 wl=1.5、freq=0.5、speed=0.2 这类值）。超出范围时再按原版的
// toInt() 截断试一次，所以原版接受的输入这里也都接受（例如 amp=70.5，原版截成 70）。
void setNumber(const String& v, bool (*setter)(float)) {
  if (!setter(v.toFloat())) setter((float)v.toInt());
}

const char INDEX_HTML[] PROGMEM =
    "<!DOCTYPE html><html><head><meta charset=\"utf-8\">"
    "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"><title>snake</title></head>"
    "<body style=\"font-family:sans-serif\"><h3>" FW_NAME " " FW_VERSION "</h3>"
    "<form method=\"post\" action=\"/relax\"><button style=\"font-size:2em;background:#e33;color:#fff\">"
    "RELAX (all servos off)</button></form><br>"
    "<form method=\"post\" action=\"/hold\"><button style=\"font-size:1.4em\">"
    "HOLD (enable one at a time)</button></form>"
    "<p><a href=\"/status\">/status (JSON)</a></p>"
    "<p>App routes (POST): /reset /mode /motion /params /direction</p></body></html>";

void setupRoutes() {
  // ---- 与原版 App 兼容的路由 ----
  server.on("/reset", HTTP_POST, [](AsyncWebServerRequest* req) {
    countHttp();
    String v;
    if (postValue(req, "value", v)) {
      logHttp("/reset", "value", v);
      if (v.toInt() == 0) cmdReset();   // 动作 NONE、停止、参数恢复默认、平滑回直
      sendText(req, 200, "good");
    } else {
      sendText(req, 404, "Error reset");
    }
  });

  server.on("/mode", HTTP_POST, [](AsyncWebServerRequest* req) {
    countHttp();
    String v;
    if (postValue(req, "value", v)) {
      logHttp("/mode", "value", v);
      const long value = v.toInt();
      if (value == 1) {
        cmdSetRunning(true);
      } else if (value == 0) {
        cmdSetRunning(false);
      }
      sendText(req, 200, "good");
    } else {
      sendText(req, 404, "Error mode");
    }
  });

  server.on("/motion", HTTP_POST, [](AsyncWebServerRequest* req) {
    countHttp();
    String v;
    if (postValue(req, "value", v)) {
      logHttp("/motion", "value", v);
      const long value = v.toInt();
      if (value == 1) {
        cmdSetMotion(MOTION_UNDULATED);
      } else if (value == 0) {
        cmdSetMotion(MOTION_CONCERTINA);   // 同原版：强制 FORWARD
      } else if (value == 2) {
        cmdSetMotion(MOTION_INCHWORM);     // 同原版：强制 FORWARD
      }
      sendText(req, 200, "good");
    } else {
      sendText(req, 404, "Error motion");
    }
  });

  // 原版用 toInt() 读数，会把 App 发来的 wl=1.5、freq=0.5..9.9、speed=0.2..4.0 截成整数
  // （freq < 1 被拒，speed < 1 变成 0 导致除零卡死）。这里先按小数读，见 setNumber()。
  // "off" 仍按原版：toInt()、map(value, 0, 180, -11, 11)、返回 String(off)，> 180 返回 "nothing"。
  server.on("/params", HTTP_POST, [](AsyncWebServerRequest* req) {
    countHttp();
    String v;
    if (postValue(req, "amp", v)) {
      logHttp("/params", "amp", v);
      setNumber(v, cmdSetAmp);
      sendText(req, 200, "good");
    } else if (postValue(req, "wl", v)) {
      logHttp("/params", "wl", v);
      setNumber(v, cmdSetWavelength);
      sendText(req, 200, "good");
    } else if (postValue(req, "freq", v)) {
      logHttp("/params", "freq", v);
      setNumber(v, cmdSetFrequency);
      sendText(req, 200, "good");
    } else if (postValue(req, "speed", v)) {
      logHttp("/params", "speed", v);
      setNumber(v, cmdSetSpeed);
      sendText(req, 200, "good");
    } else if (postValue(req, "offset", v)) {
      logHttp("/params", "offset", v);
      setNumber(v, cmdSetOffset);
      sendText(req, 200, "good");
    } else if (postValue(req, "off", v)) {
      logHttp("/params", "off", v);
      const long value = v.toInt();
      if (value <= 180) {
        const long off = map(value, 0, 180, -11, 11);
        cmdSetOffset((float)off);   // 同原版：±11 超出 -10..10，被忽略
        req->send(200, "text/html", String(off));
      } else {
        sendText(req, 200, "nothing");
      }
    } else {
      sendText(req, 404, "baaaaaaaaaad");
    }
  });

  server.on("/direction", HTTP_POST, [](AsyncWebServerRequest* req) {
    countHttp();
    String v;
    if (postValue(req, "value", v)) {
      logHttp("/direction", "value", v);
      const long value = v.toInt();
      if (value == 1) {
        cmdSetDirection(DIR_FORWARD);
      } else if (value == 0) {
        cmdSetDirection(DIR_BACKWARD);
      }
      sendText(req, 200, "ok direction");
    } else {
      sendText(req, 404, "Error direction");
    }
  });

  // ---- 新增 ----
  server.on("/relax", HTTP_POST, [](AsyncWebServerRequest* req) {
    countHttp();
    cmdRelax();   // 接了 OE 脚时这里就立刻关输出；寄存器在下一次 loop 里写
    if (LOG_HTTP) Log.println(F("http /relax"));
    sendText(req, 200, "relaxed");
  });

  server.on("/hold", HTTP_POST, [](AsyncWebServerRequest* req) {
    countHttp();
    cmdHold();
    if (LOG_HTTP) Log.println(F("http /hold"));
    sendText(req, 200, "hold");
  });

  server.on("/status", HTTP_GET, [](AsyncWebServerRequest* req) {
    countHttp();
    AsyncResponseStream* r = req->beginResponseStream("application/json");
    r->addHeader("Access-Control-Allow-Origin", "*");
    r->addHeader("Cache-Control", "no-store");
    printStatusJson(*r);
    req->send(r);
  });

  server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
    countHttp();
    req->send_P(200, "text/html", INDEX_HTML);
  });

  server.onNotFound([](AsyncWebServerRequest* req) {
    countHttp();
    req->send(404, "text/plain", "not found");
  });
}

}  // namespace

void netBegin() {
  s_staConfigured = strlen(WIFI_SSID) > 0 && strcmp(WIFI_SSID, "your-ssid") != 0;
  WiFi.persistent(false);              // 不把账号写进 flash
  WiFi.mode(WIFI_STA);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);  // 不省电，HTTP 响应快
  WiFi.hostname(WIFI_HOSTNAME);
  setupRoutes();
  s_staSinceMs = millis();
  if (s_staConfigured) {
    WiFi.setAutoReconnect(true);
    beginSta();
    Log.printf_P(PSTR("Wi-Fi: connecting to \"%s\" (fallback AP \"%s\" after %lu s)\n"), WIFI_SSID, AP_SSID,
                 (unsigned long)(WIFI_AP_FALLBACK_MS / 1000));
  } else {
    startAp(F("no SSID set in secrets.h"));
  }
  server.begin();
}

void netService() {
  const uint32_t now = millis();
  const bool conn = WiFi.status() == WL_CONNECTED;
  if (conn && !s_staWasConnected) {
    s_connectedAtMs = now;
    s_staTrying = false;
    printConnectedBanner();
  } else if (!conn && s_staWasConnected) {
    s_staSinceMs = now;
    Log.println(F("Wi-Fi: connection lost, reconnecting"));
  }
  if (conn != s_staWasConnected) s_modeWaitLogged = false;
  s_staWasConnected = conn;
  if (!s_staConfigured) {   // 只有热点：没开起来就隔 WIFI_AP_FALLBACK_MS 再试
    if (!s_apOn && now - s_staSinceMs >= WIFI_AP_FALLBACK_MS) {
      stopGaitWithoutLink();
      if (modeChangeAllowed(F("starting the AP"))) {
        s_staSinceMs = now;
        startAp(F("no SSID set in secrets.h"));
      }
    }
    return;
  }

  if (!s_apOn) {
    if (!conn && now - s_staSinceMs >= WIFI_AP_FALLBACK_MS) {
      stopGaitWithoutLink();
      if (modeChangeAllowed(F("starting the fallback AP"))) {
        Log.print(F("Wi-Fi: no connection to \"" WIFI_SSID "\" ("));
        Log.print(staStatusText(WiFi.status()));
        Log.println(F(")"));
        if (startAp(F("router not reachable"))) {
          // 热点开着时停掉后台连接（扫描信道会打乱热点），之后定时重试
          WiFi.disconnect();
          s_staTrying = false;
          s_apDefers = 0;
          s_nextTryMs = now + WIFI_AP_RETRY_MS;
        } else {
          // 热点没开起来：路由器照常在后台重连，过 WIFI_AP_FALLBACK_MS 再试一次热点（不是每次 loop 都试）
          s_staSinceMs = now;
        }
      }
    }
    return;
  }

  // 备用热点开着
  if (conn) {
    if (now - s_connectedAtMs >= WIFI_AP_STOP_MS && modeChangeAllowed(F("stopping the fallback AP"))) stopAp();
    return;
  }
  if (s_staTrying) {
    if (now - s_tryStartMs >= WIFI_AP_ATTEMPT_MS) {
      WiFi.disconnect();
      s_staTrying = false;
      s_nextTryMs = now + WIFI_AP_RETRY_MS;
    }
  } else if ((int32_t)(now - s_nextTryMs) >= 0) {
    const uint8_t clients = WiFi.softAPgetStationNum();
    if (clients > 0 && s_apDefers < WIFI_AP_MAX_DEFER) {
      // 有人连着热点：推迟（连路由器时要扫信道，热点会断一下），但最多推迟 WIFI_AP_MAX_DEFER 次
      ++s_apDefers;
      s_nextTryMs = now + WIFI_AP_RETRY_MS;
    } else {
      s_apDefers = 0;
      Log.printf_P(PSTR("Wi-Fi: retrying \"%s\"%s\n"), WIFI_SSID,
                   clients > 0 ? " (devices on the fallback AP may lose it for a moment)" : "");
      beginSta();
      s_staTrying = true;
      s_tryStartMs = now;
    }
  }
}

bool netStaConnected() {
  return WiFi.status() == WL_CONNECTED;
}

bool netApActive() {
  return s_apOn;
}

const char* netModeName() {
  if (s_apOn) return netStaConnected() ? "sta+ap" : "ap";
  return netStaConnected() ? "sta" : "connecting";
}

void netPrintAddress(Print& out) {
  if (netStaConnected()) {
    out.printf_P(PSTR("STA \"%s\" IP %s RSSI %d dBm"), WiFi.SSID().c_str(), WiFi.localIP().toString().c_str(),
                 (int)WiFi.RSSI());
  } else if (s_staConfigured) {
    out.printf_P(PSTR("STA connecting to \"%s\""), WIFI_SSID);
  } else {
    out.print(F("STA off (no SSID in secrets.h)"));
  }
  if (s_apOn) {
    out.printf_P(PSTR(", AP \"%s\" %s (%u clients)"), AP_SSID, WiFi.softAPIP().toString().c_str(),
                 (unsigned)WiFi.softAPgetStationNum());
  }
}
