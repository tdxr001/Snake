#include "console.h"

#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "app_state.h"
#include "gait.h"
#include "servo_out.h"
#include "status.h"

LogBuffer Log;

// ---------------------------------------------------------------------
// 环形缓冲
// ---------------------------------------------------------------------
size_t LogBuffer::write(uint8_t c) {
  const uint16_t next = (uint16_t)((head_ + 1) % LOG_BUF_SIZE);
  if (next == tail_) {
    ++dropped_;
    return 0;
  }
  buf_[head_] = (char)c;
  head_ = next;
  return 1;
}

size_t LogBuffer::write(const uint8_t* buf, size_t n) {
  size_t done = 0;
  while (done < n && write(buf[done]) == 1) ++done;
  if (done < n) dropped_ += (uint32_t)(n - done - 1);   // 第一次失败已计入
  return done;
}

int LogBuffer::availableForWrite() {
  const int used = (int)((head_ + LOG_BUF_SIZE - tail_) % LOG_BUF_SIZE);
  return (int)LOG_BUF_SIZE - 1 - used;
}

void LogBuffer::service() {
  int room = Serial.availableForWrite();
  while (room > 0 && tail_ != head_) {
    size_t chunk = (head_ > tail_) ? (size_t)(head_ - tail_) : (size_t)(LOG_BUF_SIZE - tail_);
    if (chunk > (size_t)room) chunk = (size_t)room;
    Serial.write(reinterpret_cast<const uint8_t*>(buf_) + tail_, chunk);
    tail_ = (uint16_t)((tail_ + chunk) % LOG_BUF_SIZE);
    room -= (int)chunk;
  }
  if (tail_ == head_ && dropped_ != reportedDropped_) {
    const uint32_t n = dropped_ - reportedDropped_;
    reportedDropped_ = dropped_;
    printf_P(PSTR("[log: %lu bytes dropped]\n"), (unsigned long)n);
  }
}

void LogBuffer::flushBlocking() {
  while (tail_ != head_) {
    const size_t chunk = (head_ > tail_) ? (size_t)(head_ - tail_) : (size_t)(LOG_BUF_SIZE - tail_);
    Serial.write(reinterpret_cast<const uint8_t*>(buf_) + tail_, chunk);
    tail_ = (uint16_t)((tail_ + chunk) % LOG_BUF_SIZE);
  }
  Serial.flush();
}

// ---------------------------------------------------------------------
// 命令行
// ---------------------------------------------------------------------
namespace {

constexpr uint8_t LINE_MAX = 96;
constexpr uint8_t ARG_MAX = 6;
char s_line[LINE_MAX];
uint8_t s_len = 0;

bool parseFloatArg(const char* s, float& v) {
  if (s == nullptr || *s == '\0') return false;
  char* end = nullptr;
  v = strtof(s, &end);
  return end != s && *end == '\0' && v == v;   // v == v：拒绝 NaN
}

bool parseLongArg(const char* s, long& v) {
  if (s == nullptr || *s == '\0') return false;
  char* end = nullptr;
  v = strtol(s, &end, 10);
  return end != s && *end == '\0';
}

bool parseServoArg(const char* s, uint8_t& i) {
  long v = 0;
  if (!parseLongArg(s, v) || v < 0 || v >= (long)N_SERVOS) {
    Log.printf_P(PSTR("servo index must be 0..%u (0 = next to the head)\n"), (unsigned)(N_SERVOS - 1));
    return false;
  }
  i = (uint8_t)v;
  return true;
}

void printHelp() {
  Log.print(F(
      "commands (servo index i = 0..11, 0 = next to the head):\n"
      "  help | status | json | list\n"
      "  test <i> <deg>        move servo i to deg (0 = straight), only while stopped and enabled\n"
      "  center <i> <us>       pulse width at straight   (calibration: gait stopped, servo standing still)\n"
      "  dir <i> <1|-1>        servo direction\n"
      "  usdeg <i> <x>         microseconds per degree (default 7.407)\n"
      "  lim <i> <min> <max>   soft limits in degrees\n"
      "  osc <hz>              PCA9685 oscillator frequency (only while relaxed)\n"
      "  oscmeasure [ch]       measure the oscillator on D5 (default ch = SERVO_CH[0])\n"
      "  save | defaults       store calibration in EEPROM (servos standing still) | reload config.h defaults (RAM)\n"
      "  relax | hold          all servos off now | re-enable one at a time\n"
      "  start | stop | reset  like the app (reset = defaults + straight)\n"
      "  motion <0|1|2>        app codes: 1 undulated, 0 concertina, 2 inchworm\n"
      "  direction <1|0>       1 forward, 0 backward\n"
      "  amp|freq|wl|off|speed <v>   gait parameters (off = offset in degrees)\n"
      "  reboot\n"));
}

void reportParam(const char* name, bool ok, float v, float lo, float hi) {
  if (ok) {
    Log.printf_P(PSTR("%s = %.2f\n"), name, (double)v);
  } else {
    Log.printf_P(PSTR("%s: %.2f out of range %.2f..%.2f, ignored (same as the original)\n"), name, (double)v,
                 (double)lo, (double)hi);
  }
}

void printCal(uint8_t i) {
  const ServoCal& s = servoOut.cal().s[i];
  Log.printf_P(PSTR("servo %u (ch %u): centre %.1f us, %.3f us/deg, dir %d, limits %.1f..%.1f deg "
                    "(effective %.1f..%.1f); not saved, 'save' stores it\n"),
               (unsigned)i, (unsigned)SERVO_CH[i], (double)s.centre_us, (double)s.us_per_deg, (int)s.dir,
               (double)s.min_deg, (double)s.max_deg, (double)servoOut.limitLo(i), (double)servoOut.limitHi(i));
}

void applyCal(uint8_t i, const ServoCal& s) {
  servoOut.setCal(i, s);
  printCal(i);
}

// 标定（center、dir、usdeg、lim、defaults）只在动作停止、舵机停稳时改：动作进行中改，限速器的速度会突变，
// 'defaults' 还会让 12 个舵机同时变速。暂停着的动作（Stop 之后）也算没停。
// 动作已经停了、舵机还在动时（'reset' 回直途中、'test' 移动中）也拒绝：换算新标定时速度清零，
// 限位收窄时被截停，都是一下急停。i = 要改的舵机，-1 = 全部（defaults）
bool calRefused(int8_t i) {
  if ((g_cmd.running && g_cmd.motion <= MOTION_INCHWORM) || !gait.idle()) {
    if (gait.idle()) {   // Start 已发，动作还没开始（舵机还没全部使能，或下一拍才开始）
      Log.println(F("refused: start pending (the gait begins once all servos are enabled): 'stop' first"));
    } else {
      Log.printf_P(PSTR("refused while a gait is active (%s): 'stop', then 'reset' (back to straight) or 'relax' first\n"),
                   gait.stateName());
    }
    return true;
  }
  if (i < 0 ? servoOut.anyMoving() : servoOut.isMoving((uint8_t)i)) {
    if (i < 0) {
      Log.println(F("refused: servos are still moving; wait until they stand still"));
    } else {
      Log.printf_P(PSTR("refused: servo %d is still moving; wait until it stands still\n"), (int)i);
    }
    return true;
  }
  return false;
}

void cmdStart() {
  const uint8_t m = g_cmd.motion;
  if (m > MOTION_INCHWORM) {
    Log.println(F("no motion selected: 'motion 1' (undulated), 'motion 0' (concertina) or 'motion 2' (inchworm)"));
    return;
  }
  cmdSetRunning(true);
  Log.printf_P(PSTR("start %s\n"), motionName(m));
  if (m == MOTION_UNDULATED && g_cmd.direction == DIR_NONE) {
    Log.println(F("  no direction chosen: the original 'backward' formula is used ('direction 1' = forward)"));
  }
  if (!servoOut.ready()) {
    Log.println(F("  servos are not all enabled ('hold' after 'relax'); the gait starts once they are"));
  }
}

void cmdOscMeasure(int argc, char** argv) {
  long ch = SERVO_CH[0];
  if (argc >= 2 && !parseLongArg(argv[1], ch)) {
    Log.println(F("usage: oscmeasure [ch]"));
    return;
  }
  if (ch < 0 || ch >= (long)PCA_CHANNELS) {
    Log.println(F("channel must be 0..15"));
    return;
  }
  const ChannelRole role = channelRole((uint8_t)ch);
  if (role != CH_SERVO) {
    Log.printf_P(PSTR("ch %ld is a %s channel: refused (only servo channels; injection channels must never output PWM)\n"),
                 ch, channelRoleName(role));
    return;
  }
  if (!servoOut.pcaOk()) {
    Log.println(F("PCA9685 not ready"));
    return;
  }
  if (!servoOut.startOscMeasure((uint8_t)ch)) {
    Log.println(F("oscmeasure not started (already running?)"));
    return;
  }
  Log.printf_P(PSTR("oscmeasure: all servos relaxed; ch %ld (servo %d) now outputs %.0f us. The servo must be "
                    "unplugged and the ch %ld signal pin jumpered to D5 (GPIO14). Measuring ~1 s...\n"),
               ch, (int)servoOnChannel((uint8_t)ch), (double)OSC_MEASURE_PULSE_US, ch);
}

void execute(char* line) {
  Log.printf_P(PSTR("> %s\n"), line);
  char* argv[ARG_MAX];
  int argc = 0;
  char* save = nullptr;
  for (char* tok = strtok_r(line, " \t", &save); tok != nullptr && argc < ARG_MAX; tok = strtok_r(nullptr, " \t", &save)) {
    argv[argc++] = tok;
  }
  if (argc == 0) return;
  for (char* p = argv[0]; *p; ++p) *p = (char)tolower((unsigned char)*p);
  const char* c = argv[0];
  uint8_t i = 0;
  float f = 0.0f;
  float f2 = 0.0f;
  long l = 0;

  if (!strcmp(c, "help") || !strcmp(c, "?")) {
    printHelp();
  } else if (!strcmp(c, "status")) {
    printStatusText(Log);
  } else if (!strcmp(c, "json")) {
    printStatusJson(Log);
    Log.println();
  } else if (!strcmp(c, "list")) {
    printServoList(Log);
  } else if (!strcmp(c, "test")) {
    if (argc != 3 || !parseServoArg(argv[1], i) || !parseFloatArg(argv[2], f)) {
      Log.println(F("usage: test <i> <deg>"));
    } else if (!servoOut.pcaOk() || servoOut.measuring()) {
      Log.println(F("PCA9685 not ready or oscmeasure running"));
    } else if (!servoOut.vplusOk()) {
      Log.printf_P(PSTR("no servo power: V+ = %.2f V (switch the UBEC on)\n"), (double)servoOut.vplusVolts());
    } else if (!servoOut.isEnabled(i)) {   // 'test' 不使能舵机：使能只走依次上电
      if (servoOut.staggerActive()) {
        Log.printf_P(PSTR("servo %u is not enabled yet: wait for 'all servos enabled'\n"), (unsigned)i);
      } else {
        Log.printf_P(PSTR("servo %u is relaxed: send 'hold' first (it enables the servos one at a time)\n"),
                     (unsigned)i);
      }
    } else if (!gait.setTest(i, f)) {
      Log.println(F("a gait is running: 'stop' first"));
    } else {
      const float d = servoOut.clampDeg(i, f);
      Log.printf_P(PSTR("servo %u (ch %u) -> %.1f deg = %.0f us%s\n"), (unsigned)i, (unsigned)SERVO_CH[i],
                   (double)d, (double)servoOut.pulseForDeg(i, d), (d != f) ? " (clamped by the limits)" : "");
    }
  } else if (!strcmp(c, "center") || !strcmp(c, "centre")) {
    if (argc != 3 || !parseServoArg(argv[1], i) || !parseFloatArg(argv[2], f)) {
      Log.println(F("usage: center <i> <us>"));
    } else if (!(f >= PULSE_MIN_US && f <= PULSE_MAX_US)) {
      Log.printf_P(PSTR("centre must be %.0f..%.0f us\n"), (double)PULSE_MIN_US, (double)PULSE_MAX_US);
    } else if (!calRefused((int8_t)i)) {
      ServoCal s = servoOut.cal().s[i];
      s.centre_us = f;
      applyCal(i, s);
    }
  } else if (!strcmp(c, "dir")) {
    if (argc != 3 || !parseServoArg(argv[1], i) || !parseLongArg(argv[2], l) || (l != 1 && l != -1)) {
      Log.println(F("usage: dir <i> <1|-1>"));
    } else if (!calRefused((int8_t)i)) {
      ServoCal s = servoOut.cal().s[i];
      s.dir = (int8_t)l;
      applyCal(i, s);
    }
  } else if (!strcmp(c, "usdeg")) {
    if (argc != 3 || !parseServoArg(argv[1], i) || !parseFloatArg(argv[2], f)) {
      Log.println(F("usage: usdeg <i> <x>"));
    } else if (!(f >= USDEG_MIN && f <= USDEG_MAX)) {
      Log.printf_P(PSTR("us/deg must be %.1f..%.1f\n"), (double)USDEG_MIN, (double)USDEG_MAX);
    } else if (!calRefused((int8_t)i)) {
      ServoCal s = servoOut.cal().s[i];
      s.us_per_deg = f;
      applyCal(i, s);
    }
  } else if (!strcmp(c, "lim")) {
    if (argc != 4 || !parseServoArg(argv[1], i) || !parseFloatArg(argv[2], f) || !parseFloatArg(argv[3], f2)) {
      Log.println(F("usage: lim <i> <min> <max>"));
    } else if (!(f >= -LIMIT_ABS_MAX && f <= 0.0f && f2 >= 0.0f && f2 <= LIMIT_ABS_MAX && f < f2)) {
      Log.printf_P(PSTR("need -%.0f <= min <= 0 <= max <= %.0f and min < max\n"), (double)LIMIT_ABS_MAX,
                   (double)LIMIT_ABS_MAX);
    } else if (!calRefused((int8_t)i)) {
      ServoCal s = servoOut.cal().s[i];
      s.min_deg = f;
      s.max_deg = f2;
      applyCal(i, s);
    }
  } else if (!strcmp(c, "osc")) {
    if (argc != 2 || !parseLongArg(argv[1], l)) {
      Log.println(F("usage: osc <hz>"));
    } else if (l < (long)PCA_OSC_MIN_HZ || l > (long)PCA_OSC_MAX_HZ) {
      Log.printf_P(PSTR("osc must be %lu..%lu Hz\n"), (unsigned long)PCA_OSC_MIN_HZ, (unsigned long)PCA_OSC_MAX_HZ);
    } else if (!servoOut.setOscHz((uint32_t)l)) {
      Log.println(F("refused: servos are enabled. A new oscillator value shifts every pulse at once. "
                    "Do 'relax', then 'osc', 'save', 'hold'"));
    } else {
      Log.printf_P(PSTR("osc = %lu Hz: prescale %u, PWM %.3f Hz (not saved; 'save' stores it)\n"),
                   (unsigned long)servoOut.cal().osc_hz, (unsigned)servoOut.prescale(), (double)servoOut.pwmHz());
    }
  } else if (!strcmp(c, "oscmeasure")) {
    cmdOscMeasure(argc, argv);
  } else if (!strcmp(c, "save")) {
    if (g_cmd.running || servoOut.anyMoving()) {
      // 写 flash 时 loop 停几十 ms，PCA 一直输出上一拍的脉宽：正在动的舵机会急停
      Log.println(F("save refused: a gait is running or servos are moving (writing the flash stops the loop "
                    "for ~45 ms). 'stop', wait until the servos stand still, then 'save'"));
    } else if (servoOut.save()) {
      Log.println(F("calibration saved to EEPROM"));
    } else {
      Log.println(F("EEPROM commit failed"));
    }
  } else if (!strcmp(c, "defaults")) {
    const uint32_t oldOsc = servoOut.cal().osc_hz;
    if (calRefused(-1)) return;
    if (servoOut.setDefaults()) {
      Log.println(F("calibration = config.h defaults (RAM only; 'save' stores it)"));
    } else {
      Log.printf_P(PSTR("refused: this would change the PCA oscillator from %lu to %lu Hz while servos are enabled, "
                        "which shifts every pulse at once. Do 'relax', then 'defaults', 'hold'\n"),
                   (unsigned long)oldOsc, (unsigned long)PCA_OSC_HZ);
    }
  } else if (!strcmp(c, "relax")) {
    cmdRelax();
    Log.println(F("relax"));
  } else if (!strcmp(c, "hold")) {
    cmdHold();
  } else if (!strcmp(c, "start")) {
    cmdStart();
  } else if (!strcmp(c, "stop")) {
    cmdSetRunning(false);
    Log.println(F("stop"));
  } else if (!strcmp(c, "reset")) {
    cmdReset();
  } else if (!strcmp(c, "motion")) {
    // App 的编号：1 蜿蜒、0 伸缩、2 尺蠖
    if (argc != 2 || !parseLongArg(argv[1], l) || l < 0 || l > 2) {
      Log.println(F("usage: motion <0|1|2>  (1 undulated, 0 concertina, 2 inchworm)"));
    } else {
      cmdSetMotion(l == 1 ? MOTION_UNDULATED : (l == 0 ? MOTION_CONCERTINA : MOTION_INCHWORM));
      Log.printf_P(PSTR("motion = %s, direction = %s\n"), motionName(g_cmd.motion), directionName(g_cmd.direction));
    }
  } else if (!strcmp(c, "direction")) {
    if (argc != 2 || !parseLongArg(argv[1], l) || (l != 0 && l != 1)) {
      Log.println(F("usage: direction <1|0>  (1 forward, 0 backward)"));
    } else {
      cmdSetDirection(l == 1 ? DIR_FORWARD : DIR_BACKWARD);
      Log.printf_P(PSTR("direction = %s\n"), directionName(g_cmd.direction));
    }
  } else if (!strcmp(c, "amp") || !strcmp(c, "freq") || !strcmp(c, "wl") || !strcmp(c, "off") ||
             !strcmp(c, "offset") || !strcmp(c, "speed")) {
    if (argc != 2 || !parseFloatArg(argv[1], f)) {
      Log.printf_P(PSTR("usage: %s <value>\n"), c);
    } else if (!strcmp(c, "amp")) {
      reportParam("amp", cmdSetAmp(f), f, AMP_MIN, AMP_MAX);
    } else if (!strcmp(c, "freq")) {
      reportParam("freq", cmdSetFrequency(f), f, FREQ_MIN, FREQ_MAX);
    } else if (!strcmp(c, "wl")) {
      reportParam("wl", cmdSetWavelength(f), f, WL_MIN, WL_MAX);
    } else if (!strcmp(c, "speed")) {
      reportParam("speed", cmdSetSpeed(f), f, SPEED_MIN, SPEED_MAX);
    } else {
      reportParam("offset", cmdSetOffset(f), f, OFFSET_MIN, OFFSET_MAX);
    }
  } else if (!strcmp(c, "reboot")) {
    Log.println(F("rebooting"));
    Log.flushBlocking();
    ESP.restart();
  } else {
    Log.println(F("unknown command; 'help' lists them"));
  }
}

}  // namespace

void consoleBegin() {
  s_len = 0;
}

void consoleService() {
  uint8_t budget = 64;   // 每次 loop 最多处理这么多字符
  while (budget-- > 0 && Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch < 0) break;
    if (ch == '\r' || ch == '\n') {
      if (s_len > 0) {
        s_line[s_len] = '\0';
        s_len = 0;
        execute(s_line);
      }
    } else if (ch == 8 || ch == 127) {   // 退格
      if (s_len > 0) --s_len;
    } else if (ch >= 32 && ch < 127 && s_len < LINE_MAX - 1) {
      s_line[s_len++] = (char)ch;
    }
  }
}
