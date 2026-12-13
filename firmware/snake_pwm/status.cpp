#include "status.h"

#include <ESP8266WiFi.h>

#include "app_state.h"
#include "config.h"
#include "console.h"
#include "gait.h"
#include "net.h"
#include "servo_out.h"

TickStats g_tick;

namespace {

constexpr uint32_t BOOT_MAGIC = 0x534E4B42UL;   // "SNKB"
constexpr uint32_t TICK_US = 1000000UL / TICK_HZ;
constexpr uint32_t TICK_WINDOW_MS = 10000;

char s_resetReason[40] = "?";
uint32_t s_bootCount = 1;
bool s_autoHold = true;
bool s_stableMarked = false;

void writeBootCount(uint32_t n) {
  uint32_t rec[3] = {BOOT_MAGIC, n, n ^ 0xA5A5A5A5UL};
  ESP.rtcUserMemoryWrite(RTC_BOOT_SLOT, rec, sizeof(rec));
}

const char* tf(bool b) {
  return b ? "true" : "false";
}

void printJsonStr(Print& o, const char* s) {
  o.write('"');
  for (; *s != '\0'; ++s) {
    const char c = *s;
    if (c == '"' || c == '\\') {
      o.write('\\');
      o.write(c);
    } else if ((uint8_t)c < 0x20) {
      o.printf_P(PSTR("\\u%04x"), (unsigned)(uint8_t)c);
    } else {
      o.write(c);
    }
  }
  o.write('"');
}

void printFloatArray(Print& o, const char* name, const float* v, uint8_t n, uint8_t decimals) {
  o.printf_P(PSTR("\"%s\":["), name);
  for (uint8_t i = 0; i < n; ++i) {
    if (i) o.write(',');
    o.print((double)v[i], decimals);
  }
  o.write(']');
}

}  // namespace

// ---------------------------------------------------------------------
// 复位原因、防重启循环
// ---------------------------------------------------------------------
void diagBegin() {
  const String r = ESP.getResetReason();
  snprintf(s_resetReason, sizeof(s_resetReason), "%s", r.c_str());

  uint32_t rec[3] = {0, 0, 0};
  uint32_t n = 1;
  if (ESP.rtcUserMemoryRead(RTC_BOOT_SLOT, rec, sizeof(rec)) && rec[0] == BOOT_MAGIC &&
      rec[2] == (rec[1] ^ 0xA5A5A5A5UL) && rec[1] < 1000) {
    n = rec[1] + 1;
  }
  writeBootCount(n);
  s_bootCount = n;
  s_autoHold = BOOT_AUTO_HOLD && n <= BOOT_LOOP_LIMIT;

  Log.printf_P(PSTR("reset reason: %s\n"), s_resetReason);
  Log.printf_P(PSTR("reset info:   %s\n"), ESP.getResetInfo().c_str());
  if (n > 1) {
    Log.printf_P(PSTR("boot #%lu without %lu s of stable running in between "
                      "(\"Power On\"/\"External System\" with no button pressed usually means a supply dip)\n"),
                 (unsigned long)n, (unsigned long)(BOOT_STABLE_MS / 1000));
  }
  if (BOOT_AUTO_HOLD && !s_autoHold) {
    Log.printf_P(PSTR("!!! %lu quick reboots in a row: servos stay relaxed. Check the servo supply, then 'hold'.\n"),
                 (unsigned long)n);
  }
  g_tick.winStartMs = millis();
}

void diagService() {
  const uint32_t now = millis();
  if (!s_stableMarked && now >= BOOT_STABLE_MS) {
    s_stableMarked = true;
    writeBootCount(0);   // 稳定运行了：下次启动从 1 数
  }
  if (now - g_tick.winStartMs >= TICK_WINDOW_MS) {
    g_tick.prevWinMaxUs = g_tick.winMaxUs;
    g_tick.winMaxUs = 0;
    g_tick.winStartMs = now;
  }
}

void diagRecordTick(uint32_t durUs) {
  g_tick.lastUs = durUs;
  if (durUs > g_tick.maxUs) g_tick.maxUs = durUs;
  if (durUs > g_tick.winMaxUs) g_tick.winMaxUs = durUs;
  if (durUs > TICK_US) ++g_tick.overruns;
  g_tick.avgUs = (g_tick.count == 0) ? (float)durUs : g_tick.avgUs + ((float)durUs - g_tick.avgUs) / 64.0f;
  ++g_tick.count;
}

bool diagAutoHoldAllowed() {
  return s_autoHold;
}

const char* diagResetReason() {
  return s_resetReason;
}

uint32_t diagBootCount() {
  return s_bootCount;
}

// ---------------------------------------------------------------------
// GET /status 与串口 'json'
// ---------------------------------------------------------------------
void printStatusJson(Print& o) {
  // 基本信息
  o.printf_P(PSTR("{\"fw\":\"%s %s\",\"uptime_s\":%lu,\"reset_reason\":"), FW_NAME, FW_VERSION,
             (unsigned long)(millis() / 1000));
  printJsonStr(o, s_resetReason);
  o.printf_P(PSTR(",\"boot_count\":%lu,\"free_heap\":%lu,\"heap_max_block\":%lu,\"http_requests\":%lu,"),
             (unsigned long)s_bootCount, (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMaxFreeBlockSize(),
             (unsigned long)g_cmd.httpCount);

  // Wi-Fi
  const bool sta = netStaConnected();
  o.printf_P(PSTR("\"wifi\":{\"mode\":\"%s\",\"sta_connected\":%s,\"ssid\":"), netModeName(), tf(sta));
  printJsonStr(o, sta ? WiFi.SSID().c_str() : "");
  o.printf_P(PSTR(",\"ip\":\"%s\",\"rssi\":%d,\"ap\":%s,\"ap_ip\":\"%s\",\"hostname\":\"%s\"},"),
             sta ? WiFi.localIP().toString().c_str() : "", sta ? (int)WiFi.RSSI() : 0, tf(netApActive()),
             netApActive() ? WiFi.softAPIP().toString().c_str() : "", WIFI_HOSTNAME);

  // App 命令（原样）
  o.printf_P(PSTR("\"motion\":\"%s\",\"running\":%s,\"direction\":\"%s\",\"amp\":%.1f,\"freq\":%.2f,\"wl\":%.2f,"
                  "\"offset\":%.1f,\"speed\":%.2f,"),
             motionName(g_cmd.motion), tf(g_cmd.running), directionName(g_cmd.direction), (double)g_cmd.amp,
             (double)g_cmd.freq, (double)g_cmd.wl, (double)g_cmd.offset, (double)g_cmd.speed);

  // 动作发生器（实际执行的值）
  o.printf_P(PSTR("\"gait\":{\"state\":\"%s\",\"active\":\"%s\",\"amp_eff\":%.1f,\"freq_eff\":%.3f,"
                  "\"period_s\":%.2f,\"period_at_freq1_s\":%.2f,\"period_limited\":%s,\"period_limit_events\":%lu,"
                  "\"wl_eff\":%.2f,\"offset_eff\":%.1f,\"envelope\":%.2f,\"run_factor\":%.2f,\"stop_mode\":\"%s\","
                  "\"keyframe_segment\":%u,\"concertina_even\":%s},"),
             gait.stateName(), motionName(gait.activeMotion()), (double)gait.ampEff(), (double)gait.effFreq(),
             (double)gait.effPeriodS(), (double)PERIOD_AT_FREQ1_S, tf(gait.periodLimited()),
             (unsigned long)gait.periodLimitEvents(), (double)gait.wlEff(), (double)gait.offsetEff(),
             (double)gait.envelope(), (double)gait.runFactor(), UNDULATION_STOP_FREEZE ? "freeze" : "flatten",
             (unsigned)gait.kfSegment(), tf(gait.concertinaEven()));

  // 输出级
  o.printf_P(PSTR("\"servo\":{\"pca_ok\":%s,\"enabled_mask\":%u,\"all_enabled\":%s,\"staggering\":%s,"
                  "\"osc_measuring\":%s,\"max_deg_per_s\":%.0f,\"max_deg_per_s2\":%.0f,\"rate_limit_events\":%lu,"
                  "\"rate_limited_ticks\":%lu,\"limited_now_mask\":%u,\"i2c_errors\":%lu,\"pca_resets\":%lu,"
                  "\"relax_count\":%lu,"),
             tf(servoOut.pcaOk()), (unsigned)servoOut.enabledMask(), tf(servoOut.allEnabled()),
             tf(servoOut.staggerActive()), tf(servoOut.measuring()), (double)MAX_DEG_PER_S, (double)MAX_DEG_PER_S2,
             (unsigned long)servoOut.rateLimitEvents(), (unsigned long)servoOut.rateLimitTicks(),
             (unsigned)servoOut.limitedMask(), (unsigned long)servoOut.i2cErrors(),
             (unsigned long)servoOut.pcaResets(), (unsigned long)servoOut.relaxCount());
  if (servoOut.vplusSense()) {
    o.printf_P(PSTR("\"vplus\":{\"sense\":true,\"v\":%.2f,\"ok\":%s,\"drops\":%lu}},"), (double)servoOut.vplusVolts(),
               tf(servoOut.vplusOk()), (unsigned long)servoOut.vplusDrops());
  } else {
    o.print(F("\"vplus\":{\"sense\":false}},"));
  }

  // 节拍
  o.printf_P(PSTR("\"tick\":{\"hz\":%u,\"last_us\":%lu,\"avg_us\":%.0f,\"max_us\":%lu,\"max_10s_us\":%lu,"
                  "\"i2c_us\":%lu,\"i2c_max_us\":%lu,\"overruns\":%lu,\"late\":%lu,\"stalls\":%lu,\"count\":%lu},"),
             (unsigned)TICK_HZ, (unsigned long)g_tick.lastUs, (double)g_tick.avgUs, (unsigned long)g_tick.maxUs,
             (unsigned long)(g_tick.prevWinMaxUs > g_tick.winMaxUs ? g_tick.prevWinMaxUs : g_tick.winMaxUs),
             (unsigned long)servoOut.lastWriteUs(), (unsigned long)servoOut.maxWriteUs(),
             (unsigned long)g_tick.overruns, (unsigned long)g_tick.late, (unsigned long)g_tick.stalls,
             (unsigned long)g_tick.count);

  // PCA9685
  o.printf_P(PSTR("\"pca\":{\"osc_hz\":%lu,\"prescale\":%u,\"pwm_hz\":%.3f,\"i2c_hz\":%lu},"),
             (unsigned long)servoOut.cal().osc_hz, (unsigned)servoOut.prescale(), (double)servoOut.pwmHz(),
             (unsigned long)I2C_CLOCK_HZ);

  // 标定
  const CalData& cal = servoOut.cal();
  float tmp[N_SERVOS];
  o.print(F("\"cal\":{\"source\":"));
  printJsonStr(o, servoOut.calSource());
  o.print(F(",\"channel\":["));
  for (uint8_t i = 0; i < N_SERVOS; ++i) {
    if (i) o.write(',');
    o.print((unsigned)SERVO_CH[i]);
  }
  o.print(F("],"));
  for (uint8_t i = 0; i < N_SERVOS; ++i) tmp[i] = cal.s[i].centre_us;
  printFloatArray(o, "centre_us", tmp, N_SERVOS, 1);
  o.write(',');
  for (uint8_t i = 0; i < N_SERVOS; ++i) tmp[i] = cal.s[i].us_per_deg;
  printFloatArray(o, "us_per_deg", tmp, N_SERVOS, 3);
  o.print(F(",\"dir\":["));
  for (uint8_t i = 0; i < N_SERVOS; ++i) {
    if (i) o.write(',');
    o.print((int)cal.s[i].dir);
  }
  o.print(F("],"));
  for (uint8_t i = 0; i < N_SERVOS; ++i) tmp[i] = cal.s[i].min_deg;
  printFloatArray(o, "min_deg", tmp, N_SERVOS, 1);
  o.write(',');
  for (uint8_t i = 0; i < N_SERVOS; ++i) tmp[i] = cal.s[i].max_deg;
  printFloatArray(o, "max_deg", tmp, N_SERVOS, 1);
  o.print(F("},"));

  // 当前姿态
  o.print(F("\"pose\":{"));
  printFloatArray(o, "target_deg", gait.targets(), N_SERVOS, 1);
  o.write(',');
  printFloatArray(o, "pos_deg", servoOut.positions(), N_SERVOS, 1);
  o.write(',');
  for (uint8_t i = 0; i < N_SERVOS; ++i) tmp[i] = servoOut.isEnabled(i) ? servoOut.pulseUs(i) : 0.0f;
  printFloatArray(o, "pulse_us", tmp, N_SERVOS, 0);
  o.print(F("},\"inject_ch\":["));
  for (uint8_t k = 0; k < N_INJECT; ++k) {
    if (k) o.write(',');
    o.print((unsigned)INJECT_CH[k]);
  }
  o.printf_P(PSTR("],\"log_dropped\":%lu}"), (unsigned long)Log.dropped());
}

// ---------------------------------------------------------------------
// 串口 'status'
// ---------------------------------------------------------------------
void printStatusText(Print& o) {
  o.printf_P(PSTR("%s %s  uptime %lu s  reset: %s  boot #%lu  heap %lu\n"), FW_NAME, FW_VERSION,
             (unsigned long)(millis() / 1000), s_resetReason, (unsigned long)s_bootCount,
             (unsigned long)ESP.getFreeHeap());
  o.print(F("Wi-Fi: "));
  netPrintAddress(o);
  o.printf_P(PSTR("; http requests %lu\n"), (unsigned long)g_cmd.httpCount);
  o.printf_P(PSTR("command: motion %s, running %s, direction %s; amp %.1f freq %.2f wl %.2f offset %.1f speed %.2f\n"),
             motionName(g_cmd.motion), g_cmd.running ? "yes" : "no", directionName(g_cmd.direction),
             (double)g_cmd.amp, (double)g_cmd.freq, (double)g_cmd.wl, (double)g_cmd.offset, (double)g_cmd.speed);
  o.printf_P(PSTR("gait: %s (%s); amp_eff %.1f, period %.2f s (freq_eff %.2f), limited %s (%lu events), "
                  "wl_eff %.2f, offset_eff %.1f, run %.2f, segment %u\n"),
             gait.stateName(), motionName(gait.activeMotion()), (double)gait.ampEff(), (double)gait.effPeriodS(),
             (double)gait.effFreq(), gait.periodLimited() ? "yes" : "no", (unsigned long)gait.periodLimitEvents(),
             (double)gait.wlEff(), (double)gait.offsetEff(), (double)gait.runFactor(), (unsigned)gait.kfSegment());
  uint8_t nEn = 0;
  for (uint8_t i = 0; i < N_SERVOS; ++i) nEn += servoOut.isEnabled(i) ? 1 : 0;
  o.printf_P(PSTR("servos: PCA %s, enabled %u/%u%s%s; rate-limit events %lu (ticks %lu); I2C errors %lu; "
                  "PCA resets %lu; relaxes %lu\n"),
             servoOut.pcaOk() ? "ok" : "NOT FOUND", (unsigned)nEn, (unsigned)N_SERVOS,
             servoOut.staggerActive() ? ", enabling" : "", servoOut.measuring() ? ", oscmeasure" : "",
             (unsigned long)servoOut.rateLimitEvents(), (unsigned long)servoOut.rateLimitTicks(),
             (unsigned long)servoOut.i2cErrors(), (unsigned long)servoOut.pcaResets(),
             (unsigned long)servoOut.relaxCount());
  if (servoOut.vplusSense()) {
    o.printf_P(PSTR("V+: %.2f V, %s, %lu drops\n"), (double)servoOut.vplusVolts(),
               servoOut.vplusOk() ? "present" : "NOT PRESENT (servos wait)", (unsigned long)servoOut.vplusDrops());
  } else {
    o.print(F("V+: not sensed (VPLUS_SENSE 0); on USB without VIN power: 'relax' before switching the UBEC on, then 'hold'\n"));
  }
  o.printf_P(PSTR("tick: %u Hz, last %lu us, avg %.0f us, max %lu us (10 s: %lu us), I2C %lu us (max %lu); "
                  "overruns %lu, late %lu, stalls %lu\n"),
             (unsigned)TICK_HZ, (unsigned long)g_tick.lastUs, (double)g_tick.avgUs, (unsigned long)g_tick.maxUs,
             (unsigned long)(g_tick.prevWinMaxUs > g_tick.winMaxUs ? g_tick.prevWinMaxUs : g_tick.winMaxUs),
             (unsigned long)servoOut.lastWriteUs(), (unsigned long)servoOut.maxWriteUs(),
             (unsigned long)g_tick.overruns, (unsigned long)g_tick.late, (unsigned long)g_tick.stalls);
  o.printf_P(PSTR("PCA: osc %lu Hz, prescale %u, PWM %.3f Hz; calibration: %s\n"),
             (unsigned long)servoOut.cal().osc_hz, (unsigned)servoOut.prescale(), (double)servoOut.pwmHz(),
             servoOut.calSource());
}

// ---------------------------------------------------------------------
// 串口 'list'
// ---------------------------------------------------------------------
void printServoList(Print& o) {
  o.print(F("PCA channels:"));
  for (uint8_t ch = 0; ch < PCA_CHANNELS; ++ch) {
    const ChannelRole r = channelRole(ch);
    if (r == CH_SERVO) {
      o.printf_P(PSTR(" %u=s%d"), (unsigned)ch, (int)servoOnChannel(ch));
    } else {
      o.printf_P(PSTR(" %u=%s"), (unsigned)ch, r == CH_INJECT ? "PWR" : "spare");
    }
  }
  o.print(F("\n(PWR = UBEC injection, spare = unused: both full-off, never written)\n"));
  o.print(F(" i ch centre_us us/deg dir   min    max | eff_lo eff_hi | target    pos pulse_us en\n"));
  const CalData& cal = servoOut.cal();
  const float* tg = gait.targets();
  const float* p = servoOut.positions();
  for (uint8_t i = 0; i < N_SERVOS; ++i) {
    const ServoCal& s = cal.s[i];
    o.printf_P(PSTR("%2u %2u  %7.1f %6.3f  %+d %6.1f %6.1f | %6.1f %6.1f | %6.1f %6.1f %8.0f %s\n"), (unsigned)i,
               (unsigned)SERVO_CH[i], (double)s.centre_us, (double)s.us_per_deg, (int)s.dir, (double)s.min_deg,
               (double)s.max_deg, (double)servoOut.limitLo(i), (double)servoOut.limitHi(i), (double)tg[i],
               (double)p[i], (double)(servoOut.isEnabled(i) ? servoOut.pulseUs(i) : 0.0f),
               servoOut.isEnabled(i) ? "yes" : "no");
  }
  o.printf_P(PSTR("osc %lu Hz, calibration source: %s\n"), (unsigned long)cal.osc_hz, servoOut.calSource());
}
