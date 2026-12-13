#include "servo_out.h"

#include <EEPROM.h>
#include <Wire.h>
#include <math.h>
#include <stddef.h>

#include "console.h"

ServoOut servoOut;

namespace {

constexpr uint16_t FULL_OFF = 0x1000;            // LEDn_OFF_H 的 bit4：该路全关
constexpr uint32_t CAL_MAGIC = 0x434B4E53UL;     // "SNKC"
constexpr uint16_t CAL_VERSION = 1;
constexpr float RL_EPS_DEG_S = 1.0f;             // 速度被削掉超过这个值才算一次限速
constexpr float MOVING_DEG_S = 1.0f;             // isMoving()：速度超过这个值算在动
constexpr float LIMIT_BRAKE_SHARE = 0.9f;        // 软限位刹车用 0.9·amax，给节拍长短不一留余量
constexpr uint32_t I2C_STRETCH_LIMIT_US = 2000;  // PCA9685 不拉长时钟；总线卡住时最多等 2 ms

struct CalBlob {
  uint32_t magic;
  uint16_t version;
  uint16_t size;
  CalData data;
  uint32_t crc;   // 前面所有字节的 CRC32
};
static_assert(sizeof(CalBlob) <= 4096, "calibration blob must fit into one flash sector");

uint32_t crc32(const uint8_t* p, size_t n) {
  uint32_t c = 0xFFFFFFFFUL;
  while (n--) {
    c ^= *p++;
    for (uint8_t k = 0; k < 8; ++k) {
      c = (c & 1u) ? ((c >> 1) ^ 0xEDB88320UL) : (c >> 1);
    }
  }
  return ~c;
}

inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

void fillDefaults(CalData& d) {
  d.osc_hz = PCA_OSC_HZ;
  for (uint8_t i = 0; i < N_SERVOS; ++i) {
    ServoCal& s = d.s[i];
    s.centre_us = DEFAULT_CENTRE_US[i];
    s.us_per_deg = DEFAULT_US_PER_DEG;
    s.min_deg = DEFAULT_MIN_DEG;
    s.max_deg = DEFAULT_MAX_DEG;
    s.dir = DEFAULT_DIR[i] < 0 ? -1 : 1;
    s.reserved[0] = 0;
    s.reserved[1] = 0;
    s.reserved[2] = 0;
  }
}

// 写成 !(x >= lo && x <= hi) 的形式，NaN 也会被判为无效
bool calValid(const CalData& d, const char** why) {
  if (d.osc_hz < PCA_OSC_MIN_HZ || d.osc_hz > PCA_OSC_MAX_HZ) {
    *why = "osc_hz out of range";
    return false;
  }
  for (uint8_t i = 0; i < N_SERVOS; ++i) {
    const ServoCal& s = d.s[i];
    if (!(s.centre_us >= PULSE_MIN_US && s.centre_us <= PULSE_MAX_US)) {
      *why = "centre_us out of range";
      return false;
    }
    if (!(s.us_per_deg >= USDEG_MIN && s.us_per_deg <= USDEG_MAX)) {
      *why = "us_per_deg out of range";
      return false;
    }
    if (s.dir != 1 && s.dir != -1) {
      *why = "dir is not +1/-1";
      return false;
    }
    if (!(s.min_deg >= -LIMIT_ABS_MAX && s.min_deg <= 0.0f && s.max_deg >= 0.0f &&
          s.max_deg <= LIMIT_ABS_MAX && s.min_deg < s.max_deg)) {
      *why = "soft limits invalid";
      return false;
    }
  }
  return true;
}

// ---- 振荡器测量：D5 上的边沿中断，用 CPU 周期计数器计时（80 MHz 时 12.5 ns 分辨率）----
volatile bool s_armed = false;
volatile bool s_haveRise = false;
volatile bool s_high = false;
volatile uint32_t s_firstRise = 0;
volatile uint32_t s_lastRise = 0;
volatile uint32_t s_nPeriods = 0;
volatile uint32_t s_nHigh = 0;
volatile uint32_t s_sumHigh = 0;

void IRAM_ATTR calIsr() {
  const uint32_t c = ESP.getCycleCount();
  if (!s_armed) return;
  if (GPIP(CAL_PIN)) {           // 上升沿
    if (s_haveRise) {
      s_nPeriods = s_nPeriods + 1;
    } else {
      s_firstRise = c;
      s_haveRise = true;
    }
    s_lastRise = c;
    s_high = true;
  } else if (s_high) {           // 下降沿
    s_sumHigh = s_sumHigh + (c - s_lastRise);
    s_nHigh = s_nHigh + 1;
    s_high = false;
  }
}

void resetIsrCounters() {
  noInterrupts();
  s_armed = false;
  s_haveRise = false;
  s_high = false;
  s_firstRise = 0;
  s_lastRise = 0;
  s_nPeriods = 0;
  s_nHigh = 0;
  s_sumHigh = 0;
  interrupts();
}

}  // namespace

// ---------------------------------------------------------------------
// 通道角色
// ---------------------------------------------------------------------
ChannelRole channelRole(uint8_t ch) {
  for (uint8_t i = 0; i < N_SERVOS; ++i) {
    if (SERVO_CH[i] == ch) return CH_SERVO;
  }
  for (uint8_t k = 0; k < N_INJECT; ++k) {
    if (INJECT_CH[k] == ch) return CH_INJECT;
  }
  return CH_SPARE;
}

const char* channelRoleName(ChannelRole r) {
  switch (r) {
    case CH_SERVO:  return "servo";
    case CH_INJECT: return "power-inject";
    default:        return "spare";
  }
}

int8_t servoOnChannel(uint8_t ch) {
  for (uint8_t i = 0; i < N_SERVOS; ++i) {
    if (SERVO_CH[i] == ch) return (int8_t)i;
  }
  return -1;
}

// ---------------------------------------------------------------------
// 开机
// ---------------------------------------------------------------------
bool ServoOut::begin() {
  buildRuns();
  for (uint8_t i = 0; i < N_SERVOS; ++i) {
    phase_[i] = (uint16_t)(((uint32_t)i * PULSE_PHASE_STEP) % 4096u);
  }
  loadCal();
  for (uint8_t i = 0; i < N_SERVOS; ++i) computeLimits(i);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  // 总线恢复：ESP 在读 PCA 的途中复位时，PCA 可能还拉着 SDA，之后每次写都失败。
  // status() 发现 SDA 被拉低就补打最多 20 个时钟，让 PCA 放开总线
  Wire.status();
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setClockStretchLimit(I2C_STRETCH_LIMIT_US);
  nextCheckMs_ = millis() + PCA_CHECK_MS;
#if VPLUS_SENSE
  vplusV_ = (float)analogRead(A0) * (VPLUS_FULL_SCALE_V / 1023.0f);
  Log.printf_P(PSTR("V+ sense on A0: %.2f V now; servos are enabled only after V+ >= %.1f V for %u ms\n"),
               (double)vplusV_, (double)VPLUS_ON_V, (unsigned)VPLUS_ON_MS);
#endif

  // 第一件事：16 路全关（ALL_LED_OFF_H 的 bit4）。只在开机做这一次；之后进电/空闲通道永远不写。
  // ESP 单独复位而 PCA 还在输出旧脉冲时，这一步让舵机立刻放松，也避免下面 begin() 里
  // 临时设成 1 kHz 时把旧占空比送给舵机。
  if (!writeReg(PCA9685_ALLLED_OFF_H, 0x10)) {
    Log.println(F("PCA9685 not found at 0x40 (check D1->SCL, D2->SDA, 3V->VCC, G->GND); retrying every second"));
    pcaOk_ = false;
    return false;
  }
  bootInitDone_ = true;
  if (!initChip()) {
    Log.println(F("PCA9685 init failed; retrying every second"));
    return false;
  }
  Log.printf_P(PSTR("PCA9685 ok: osc %lu Hz, prescale %u, PWM %.2f Hz, I2C %lu Hz, all 16 channels off\n"),
               (unsigned long)cal_.osc_hz, (unsigned)prescale_, (double)pwmHz(), (unsigned long)I2C_CLOCK_HZ);
  return true;
}

bool ServoOut::initChip() {
  if (!driver_.begin()) {   // begin()：探测地址、MODE1 重启、设 1 kHz（此时各路已全关）
    pcaOk_ = false;
    return false;
  }
  Wire.setClock(I2C_CLOCK_HZ);                   // begin() 里重新调用了 Wire.begin()
  Wire.setClockStretchLimit(I2C_STRETCH_LIMIT_US);
  driver_.setOscillatorFrequency(cal_.osc_hz);   // 必须放在 begin() 之后：begin() 会重设成 25 MHz
  driver_.setPWMFreq(SERVO_PWM_HZ);              // 同时打开寄存器自动递增（AI）
  driver_.setOutputMode(true);                   // 推挽输出
  prescale_ = driver_.readPrescale();
  updateTicksPerUs();
  uint8_t m1 = 0;
  if (!readReg(PCA9685_MODE1, m1)) {
    pcaOk_ = false;
    return false;
  }
  pcaOk_ = true;
  checkFails_ = 0;
  return true;
}

// 每秒一次：读 MODE1 和 PRESCALE。PCA 掉电复位后 MODE1 是 SLEEP、PRESCALE 是 30，
// 这时舵机已经没有脉冲；为安全起见保持放松，等 'hold'。
void ServoOut::checkChip() {
  if (!pcaOk_) {
    Wire.status();   // 重试前先做总线恢复（见 begin()）
    if (!bootInitDone_) {
      if (!writeReg(PCA9685_ALLLED_OFF_H, 0x10)) return;   // 还没找到
      bootInitDone_ = true;
    } else if (!writeServos()) {                          // enabled_ 为 0：舵机通道写全关
      return;
    }
    if (initChip()) {
      Log.printf_P(PSTR("PCA9685 found: prescale %u, PWM %.2f Hz; servos stay relaxed until 'hold'\n"),
                   (unsigned)prescale_, (double)pwmHz());
    }
    return;
  }

  uint8_t m1 = 0;
  uint8_t ps = 0;
  if (!readReg(PCA9685_MODE1, m1) || !readReg(PCA9685_PRESCALE, ps)) {
    ++i2cErrors_;
    if (++checkFails_ >= 2) {
      dropOutputs();
      pcaOk_ = false;
      Log.println(F("PCA9685 not responding: outputs treated as off, retrying"));
    }
    return;
  }
  checkFails_ = 0;
  if ((m1 & MODE1_SLEEP) || !(m1 & MODE1_AI) || ps != prescale_) {
    ++pcaResets_;
    Log.printf_P(PSTR("PCA9685 reset detected (MODE1=0x%02X PRESCALE=%u; power dip?): servos relaxed, send 'hold'\n"),
                 (unsigned)m1, (unsigned)ps);
    relaxAll();
    initChip();
  }
}

void ServoOut::service() {
  serviceVplus();
  if (oscState_ != OSC_IDLE) {
    serviceOsc();
    return;
  }
  const uint32_t now = millis();
  if ((int32_t)(now - nextCheckMs_) < 0) return;
  nextCheckMs_ = now + PCA_CHECK_MS;
  checkChip();
}

// ---------------------------------------------------------------------
// V+ 检测（可选，VPLUS_SENSE = 1）：A0 每 50 ms 读一次
// 没电时舵机全关，依次使能也等着；运行中掉电就全关，来电后自动依次使能（有次数限制）。
// 这样不管 UBEC 和 NodeMCU 谁先通电、UBEC 中途断过（超过约 100 ms）没有，舵机都不会同时起动。
// 例外：VIN 接着 V+ 又插着 USB 时，USB 倒送让 V+ 留在 VPLUS_OFF_V 以上，拔电池不算掉电（见 config.h）。
// ---------------------------------------------------------------------
void ServoOut::serviceVplus() {
#if VPLUS_SENSE
  const uint32_t now = millis();
  if ((int32_t)(now - vpNextMs_) < 0) return;
  vpNextMs_ = now + 50;   // analogRead 不要太频繁（太频繁会干扰 Wi-Fi）
  vplusV_ = (float)analogRead(A0) * (VPLUS_FULL_SCALE_V / 1023.0f);

  if (!vplusOk_) {
    if (vplusV_ < VPLUS_ON_V) {
      vpHigh_ = false;
      return;
    }
    if (!vpHigh_) {
      vpHigh_ = true;
      vpHighSinceMs_ = now;
    }
    if (now - vpHighSinceMs_ >= VPLUS_ON_MS) {
      vplusOk_ = true;
      vpLowCount_ = 0;
      Log.printf_P(PSTR("V+ present: %.2f V%s\n"), (double)vplusV_,
                   staggerActive_ ? ", enabling servos one at a time" : "");
    }
    return;
  }

  if (vplusV_ >= VPLUS_OFF_V) {
    vpLowCount_ = 0;
    return;
  }
  if (++vpLowCount_ < 2) return;   // 连续两次（100 ms）才算掉电
  vplusOk_ = false;
  vpHigh_ = false;
  ++vplusDrops_;
  const bool wasOn = anyEnabled() || staggerActive_;
  if (!wasOn) {
    Log.printf_P(PSTR("V+ lost (%.2f V); servos were off\n"), (double)vplusV_);
    return;
  }
  relaxAll();   // 掉电：全关。来电时舵机若还收着脉冲，会 12 个一起起动
  if (vpDropsInWin_ == 0 || now - vpWinStartMs_ > 60000UL) {
    vpWinStartMs_ = now;
    vpDropsInWin_ = 0;
  }
  ++vpDropsInWin_;
  if (vpDropsInWin_ <= VPLUS_MAX_RESUMES) {
    Log.printf_P(PSTR("V+ lost (%.2f V): servos relaxed; they are enabled one at a time again when V+ is back\n"),
                 (double)vplusV_);
    startStagger(0);   // 等 V+ 回来
  } else {
    Log.printf_P(PSTR("V+ lost (%.2f V) %u times within 60 s: servos stay relaxed. Check the servo supply, then 'hold'\n"),
                 (double)vplusV_, (unsigned)vpDropsInWin_);
  }
#endif
}

// ---------------------------------------------------------------------
// 使能 / 放松
// ---------------------------------------------------------------------
void ServoOut::dropOutputs() {
  enabled_ = 0;
  staggerActive_ = false;
  limitedMask_ = 0;
  ++relaxCount_;
  for (uint8_t i = 0; i < N_SERVOS; ++i) {
    vel_[i] = 0.0f;
    ticks_[i] = 0;
  }
}

void ServoOut::relaxAll() {
#if OE_PIN >= 0
  digitalWrite(OE_PIN, HIGH);   // 先用 OE 关掉全部输出，再写寄存器
#endif
  if (oscState_ != OSC_IDLE) {
    detachInterrupt(digitalPinToInterrupt(CAL_PIN));
    s_armed = false;
    oscState_ = OSC_IDLE;
    Log.println(F("oscmeasure aborted"));
  }
  dropOutputs();
  if (pcaOk_) writeServos();   // 12 路舵机通道全关（进电/空闲通道不碰）
}

void ServoOut::startStagger(uint32_t delayMs) {
  if (!pcaOk_) {
    Log.println(F("hold: PCA9685 not ready"));
    return;
  }
  if (oscState_ != OSC_IDLE) {
    Log.println(F("hold: oscmeasure running"));
    return;
  }
  if (allEnabled()) {
    Log.println(F("hold: all servos already enabled"));
    return;
  }
  if (staggerActive_) {   // 不重新开始：重复的 'hold'（网页按钮连点）不能把间隔缩短
    Log.println(F("hold: already enabling servos one at a time, keeping the running schedule"));
    return;
  }
  staggerActive_ = true;
  staggerNext_ = 0;
  staggerDueMs_ = millis() + delayMs;
  Log.printf_P(PSTR("enabling servos one at a time at centre, %u ms apart%s\n"), (unsigned)STARTUP_STAGGER_MS,
               vplusOk_ ? "" : " (waiting for servo power on V+)");
}

void ServoOut::serviceStagger() {
  if (!staggerActive_) return;
  if (!pcaOk_ || oscState_ != OSC_IDLE) {
    staggerActive_ = false;
    return;
  }
  if (!vplusOk_) {   // V+ 没电：等着。来电（稳定 VPLUS_ON_MS）后接着使能，开机的 STARTUP_DELAY_MS 照样算
    if ((int32_t)(millis() - staggerDueMs_) > 0) staggerDueMs_ = millis();
    return;
  }
  if ((int32_t)(millis() - staggerDueMs_) < 0) return;
  if (millis() - lastEnableMs_ < STARTUP_STAGGER_MS) return;   // 例如 relax 后马上 hold：离上一次使能也要够久
  while (staggerNext_ < N_SERVOS && (enabled_ & (1u << staggerNext_))) ++staggerNext_;
  if (staggerNext_ < N_SERVOS) {
    enableServo(staggerNext_);
    Log.printf_P(PSTR("servo %u (ch %u) enabled\n"), (unsigned)staggerNext_, (unsigned)SERVO_CH[staggerNext_]);
    ++staggerNext_;
    staggerDueMs_ = millis() + STARTUP_STAGGER_MS;
  }
  if (allEnabled()) {
    staggerActive_ = false;
    Log.println(F("all servos enabled"));
  }
}

void ServoOut::enableServo(uint8_t i) {
  if (i >= N_SERVOS || !pcaOk_ || oscState_ != OSC_IDLE || !vplusOk_) return;
  const uint16_t bit = (uint16_t)(1u << i);
  if (enabled_ & bit) return;
#if OE_PIN >= 0
  digitalWrite(OE_PIN, LOW);
#endif
  pos_[i] = clampDeg(i, 0.0f);   // 在中位使能
  vel_[i] = 0.0f;
  lastTgt_[i] = pos_[i];
  enabled_ |= bit;
  lastEnableMs_ = millis();
}

bool ServoOut::isMoving(uint8_t i) const {
  return isEnabled(i) && fabsf(vel_[i]) > MOVING_DEG_S;
}

bool ServoOut::anyMoving() const {
  for (uint8_t i = 0; i < N_SERVOS; ++i) {
    if (isMoving(i)) return true;
  }
  return false;
}

void ServoOut::onStall() {
  for (uint8_t i = 0; i < N_SERVOS; ++i) {
    vel_[i] = 0.0f;
    lastTgt_[i] = pos_[i];
  }
}

// ---------------------------------------------------------------------
// 每拍：限位 -> 限速/限加速度 -> 脉宽 -> 写 PCA
//
// 每个舵机一个二阶限幅器：速度 = 目标自身的速度（前馈）+ 追落后量的纠偏，
// 纠偏速度按"能以 amax/2 刹住"封顶，所以追上静止目标时不冲过头；
// 然后速度限在 ±vmax、每拍速度变化限在 ±amax·dt。目标跳变（原版的 0->180° 跳、
// 复位、上电）就这样变成舵机跟得上的平滑运动，不会出现接近堵转的电流尖峰。
// 朝软限位走时速度不超过"以 0.9·amax 每拍减速、最后一拍正好走到限位上"的速度（limitBrakeSpeed）。
// 这一步放在限加速度之前，所以节拍均匀时朝限位刹车约 0.9·amax，最后一拍正好走到限位上。
// 上一拍长、这一拍短时（节拍抖动）按上一拍算的速度这一拍减不下来，由最后的截断停在限位上。
// 那一拍的刹车会超过 2000 °/s²，前后两拍长短差得越多越大（仿真里约 2,500–3,800 °/s²，见 README 10.2）。
// ---------------------------------------------------------------------
void ServoOut::update(const float* targets, float dt, float vmax) {
  if (oscState_ != OSC_IDLE || !(dt > 0.0f)) return;
  if (!(vmax > 0.0f) || vmax > MAX_DEG_PER_S) vmax = MAX_DEG_PER_S;
  const bool countEvents = vmax > POSE_DEG_PER_S;   // 回直、'test' 这些有意放慢的移动不计
  const float amax = MAX_DEG_PER_S2;
  const float dvMax = amax * dt;
  uint16_t limited = 0;

  for (uint8_t i = 0; i < N_SERVOS; ++i) {
    const uint16_t bit = (uint16_t)(1u << i);
    if (!(enabled_ & bit)) {
      ticks_[i] = 0;
      continue;
    }
    const float lo = lo_[i];
    const float hi = hi_[i];
    float tgt = targets[i];
    if (!(tgt == tgt)) tgt = lastTgt_[i];   // NaN 保护
    tgt = clampf(tgt, lo, hi);

    // 前馈：目标自身的速度（目标跳变时按 vmax 封顶）
    const float vffRaw = (tgt - lastTgt_[i]) / dt;
    const float vff = clampf(vffRaw, -vmax, vmax);
    // 纠偏：追上一拍目标的落后量
    const float e = lastTgt_[i] - pos_[i];
    const float ae = fabsf(e);
    float corr = fminf(ae / dt, sqrtf(amax * ae));
    if (e < 0.0f) corr = -corr;

    float vDes = clampf(vff + corr, -vmax, vmax);
    // 软限位：朝限位走的速度不超过刚好能停在限位上的速度（已在限位上或限位外时为 0）
    const float p = pos_[i];
    vDes = fminf(vDes, limitBrakeSpeed(hi - p, LIMIT_BRAKE_SHARE * amax, dt));
    vDes = fmaxf(vDes, -limitBrakeSpeed(p - lo, LIMIT_BRAKE_SHARE * amax, dt));
    float vNew = clampf(vDes, vel_[i] - dvMax, vel_[i] + dvMax);

    // 保险：这一拍会越过限位就停在限位上，速度按这一拍实际走的距离算，下一拍再由加速度限幅减到 0
    // （已经在限位外时原地不动，不往回跳）
    float np = p + vNew * dt;
    if (vNew > 0.0f && np > hi) {
      np = fmaxf(p, hi);
      vNew = (np - p) / dt;
    } else if (vNew < 0.0f && np < lo) {
      np = fminf(p, lo);
      vNew = (np - p) / dt;
    }
    pos_[i] = np;
    vel_[i] = vNew;
    lastTgt_[i] = tgt;

    if (countEvents && fabsf((vffRaw + corr) - vNew) > RL_EPS_DEG_S) {
      limited |= bit;
      ++rlTicks_;
      if (!(limitedMask_ & bit)) ++rlEvents_;
    }

    const ServoCal& s = cal_.s[i];
    const float us = clampf(s.centre_us + (float)s.dir * s.us_per_deg * np, PULSE_MIN_US, PULSE_MAX_US);
    pulseUs_[i] = us;
    long t = lroundf(us * ticksPerUs_);
    if (t < 1) t = 1;
    if (t > 4095) t = 4095;
    ticks_[i] = (uint16_t)t;
  }
  limitedMask_ = limited;

  if (pcaOk_) {
    const uint32_t t0 = micros();
    writeServos();
    lastWriteUs_ = micros() - t0;
    if (lastWriteUs_ > maxWriteUs_) maxWriteUs_ = lastWriteUs_;
  }
}

// 通道号连续的舵机合成一组，用 PCA 的寄存器自动递增一次写完（默认 4 组 × 3 路）。
// 只写舵机通道：进电/空闲通道不在任何一组里。
void ServoOut::buildRuns() {
  uint8_t order[N_SERVOS];
  for (uint8_t i = 0; i < N_SERVOS; ++i) order[i] = i;
  for (int a = 1; a < (int)N_SERVOS; ++a) {   // 按通道号插入排序
    const uint8_t v = order[a];
    int b = a - 1;
    while (b >= 0 && SERVO_CH[order[b]] > SERVO_CH[v]) {
      order[b + 1] = order[b];
      --b;
    }
    order[b + 1] = v;
  }
  nRuns_ = 0;
  for (uint8_t k = 0; k < N_SERVOS; ++k) {
    const uint8_t s = order[k];
    const uint8_t ch = SERVO_CH[s];
    if (nRuns_ > 0) {
      Run& r = runs_[nRuns_ - 1];
      if (r.firstCh + r.count == ch && r.count < 7) {
        r.servo[r.count++] = s;
        continue;
      }
    }
    Run& r = runs_[nRuns_++];
    r.firstCh = ch;
    r.count = 1;
    r.servo[0] = s;
  }
}

bool ServoOut::writeServos() {
  bool ok = true;
  for (uint8_t r = 0; r < nRuns_; ++r) {
    const Run& run = runs_[r];
    Wire.beginTransmission(PCA_I2C_ADDR);
    Wire.write((uint8_t)(PCA9685_LED0_ON_L + 4 * run.firstCh));
    for (uint8_t k = 0; k < run.count; ++k) {
      const uint8_t i = run.servo[k];
      uint16_t on = 0;
      uint16_t off = FULL_OFF;
      if (ticks_[i] != 0) {
        on = phase_[i];                                    // 各路脉冲起点错开
        off = (uint16_t)((on + ticks_[i]) & 0x0FFF);       // 跨周期边界时 PCA 自己处理
      }
      Wire.write((uint8_t)(on & 0xFF));
      Wire.write((uint8_t)(on >> 8));
      Wire.write((uint8_t)(off & 0xFF));
      Wire.write((uint8_t)(off >> 8));
    }
    if (Wire.endTransmission() != 0) {
      ok = false;
      ++i2cErrors_;
    }
  }
  return ok;
}

bool ServoOut::writeChannel(uint8_t ch, uint16_t on, uint16_t off) {
  if (channelRole(ch) != CH_SERVO) return false;   // 进电/空闲通道永远不写
  Wire.beginTransmission(PCA_I2C_ADDR);
  Wire.write((uint8_t)(PCA9685_LED0_ON_L + 4 * ch));
  Wire.write((uint8_t)(on & 0xFF));
  Wire.write((uint8_t)(on >> 8));
  Wire.write((uint8_t)(off & 0xFF));
  Wire.write((uint8_t)(off >> 8));
  const bool ok = Wire.endTransmission() == 0;
  if (!ok) ++i2cErrors_;
  return ok;
}

bool ServoOut::writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(PCA_I2C_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool ServoOut::readReg(uint8_t reg, uint8_t& val) {
  Wire.beginTransmission(PCA_I2C_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(PCA_I2C_ADDR, (uint8_t)1) != 1) return false;
  val = (uint8_t)Wire.read();
  return true;
}

// ---------------------------------------------------------------------
// 标定
// ---------------------------------------------------------------------
float ServoOut::clampDeg(uint8_t i, float deg) const {
  return clampf(deg, lo_[i], hi_[i]);
}

float ServoOut::pulseForDeg(uint8_t i, float deg) const {
  const ServoCal& s = cal_.s[i];
  return clampf(s.centre_us + (float)s.dir * s.us_per_deg * clampDeg(i, deg), PULSE_MIN_US, PULSE_MAX_US);
}

float ServoOut::pwmHz() const {
  return (float)cal_.osc_hz / (4096.0f * (float)(prescale_ + 1));
}

void ServoOut::updateTicksPerUs() {
  ticksPerUs_ = (float)cal_.osc_hz / (1e6f * (float)(prescale_ + 1));
}

// 有效限位 = 软限位 ∩ 让脉宽留在 [PULSE_MIN_US, PULSE_MAX_US] 的角度范围
void ServoOut::computeLimits(uint8_t i) {
  const ServoCal& s = cal_.s[i];
  const float k = (float)s.dir * s.us_per_deg;
  float a = (PULSE_MIN_US - s.centre_us) / k;
  float b = (PULSE_MAX_US - s.centre_us) / k;
  if (a > b) {
    const float t = a;
    a = b;
    b = t;
  }
  float lo = fmaxf(s.min_deg, a);
  float hi = fminf(s.max_deg, b);
  if (lo > hi) {
    lo = clampf(0.0f, a, b);
    hi = lo;
  }
  lo_[i] = lo;
  hi_[i] = hi;
}

// 标定改了以后（old = 改之前的值），把当前输出的脉宽换算成新标定下的角度：输出不跳，之后由限速器慢慢走到目标。
// 中位、方向、每度微秒数都没变时（例如只改了限位）角度的含义没变，位置和速度都保持
void ServoOut::rebase(uint8_t i, const ServoCal& old) {
  const ServoCal& s = cal_.s[i];
  if (s.centre_us == old.centre_us && s.dir == old.dir && s.us_per_deg == old.us_per_deg) return;
  if (!(enabled_ & (1u << i))) return;
  pos_[i] = (pulseUs_[i] - s.centre_us) / ((float)s.dir * s.us_per_deg);
  vel_[i] = 0.0f;
}

void ServoOut::setCal(uint8_t i, const ServoCal& s) {
  if (i >= N_SERVOS) return;
  const ServoCal old = cal_.s[i];
  cal_.s[i] = s;
  computeLimits(i);
  rebase(i, old);
}

bool ServoOut::setDefaults() {
  const uint32_t oldOsc = cal_.osc_hz;
  if (PCA_OSC_HZ != oldOsc && anyEnabled()) return false;   // 振荡器要变：先 relax
  CalData d;
  fillDefaults(d);
  for (uint8_t i = 0; i < N_SERVOS; ++i) setCal(i, d.s[i]);   // 标定真变了的舵机才重新换算
  cal_.osc_hz = d.osc_hz;
  if (cal_.osc_hz != oldOsc) applyOsc();
  snprintf(calSource_, sizeof(calSource_), "defaults (not saved)");
  return true;
}

bool ServoOut::setOscHz(uint32_t hz) {
  if (hz == cal_.osc_hz) return true;
  if (anyEnabled()) return false;
  cal_.osc_hz = hz;
  applyOsc();
  return true;
}

// 只在所有舵机都放松时调用（setOscHz、setDefaults、oscmeasure 都保证了这一点）
void ServoOut::applyOsc() {
  if (!pcaOk_) {   // 下次初始化时生效
    updateTicksPerUs();
    return;
  }
  driver_.setOscillatorFrequency(cal_.osc_hz);
  driver_.setPWMFreq(SERVO_PWM_HZ);   // 内部会让振荡器停约 5 ms
  prescale_ = driver_.readPrescale();
  updateTicksPerUs();
}

void ServoOut::loadCal() {
  CalBlob b;
  memset(&b, 0, sizeof(b));
  EEPROM.begin(sizeof(CalBlob));
  EEPROM.get(0, b);
  EEPROM.end();

  const char* why = nullptr;
  if (b.magic != CAL_MAGIC) {
    why = "nothing saved yet";
  } else if (b.version != CAL_VERSION || b.size != sizeof(CalBlob)) {
    why = "saved data has another version";
  } else if (b.crc != crc32(reinterpret_cast<const uint8_t*>(&b), offsetof(CalBlob, crc))) {
    why = "CRC error";
  } else {
    calValid(b.data, &why);
  }

  if (why != nullptr) {
    fillDefaults(cal_);
    snprintf(calSource_, sizeof(calSource_), "defaults (%s)", why);
  } else {
    cal_ = b.data;
    snprintf(calSource_, sizeof(calSource_), "eeprom");
  }
  Log.printf_P(PSTR("calibration: %s\n"), calSource_);
}

bool ServoOut::save() {
  CalBlob b;
  memset(&b, 0, sizeof(b));
  b.magic = CAL_MAGIC;
  b.version = CAL_VERSION;
  b.size = (uint16_t)sizeof(CalBlob);
  b.data = cal_;
  b.crc = crc32(reinterpret_cast<const uint8_t*>(&b), offsetof(CalBlob, crc));
  EEPROM.begin(sizeof(CalBlob));
  EEPROM.put(0, b);
  const bool ok = EEPROM.commit();
  EEPROM.end();
  if (ok) snprintf(calSource_, sizeof(calSource_), "eeprom");
  return ok;
}

// ---------------------------------------------------------------------
// PCA 振荡器校准：被测通道输出已知脉宽，在 D5 上量周期和高电平时间
// ---------------------------------------------------------------------
bool ServoOut::startOscMeasure(uint8_t ch) {
  if (!pcaOk_ || oscState_ != OSC_IDLE) return false;
  if (ch >= PCA_CHANNELS || channelRole(ch) != CH_SERVO) return false;
  relaxAll();                  // 先让所有舵机放松
  oscCh_ = ch;
  oscState_ = OSC_WAIT;
  oscT0_ = millis();
  return true;
}

void ServoOut::serviceOsc() {
  const uint32_t now = millis();
  if (oscState_ == OSC_WAIT) {
    if (now - oscT0_ < 100) return;
    oscTicks_ = (uint16_t)lroundf(OSC_MEASURE_PULSE_US * ticksPerUs_);
    if (!writeChannel(oscCh_, 0, oscTicks_)) {
      oscState_ = OSC_IDLE;
      Log.println(F("oscmeasure: I2C write failed"));
      return;
    }
#if OE_PIN >= 0
    digitalWrite(OE_PIN, LOW);
#endif
    pinMode(CAL_PIN, INPUT_PULLUP);
    resetIsrCounters();
    attachInterrupt(digitalPinToInterrupt(CAL_PIN), calIsr, CHANGE);
    oscArmMs_ = now + 80;      // 跳过刚开始的几个脉冲
    oscT0_ = now;
    oscState_ = OSC_RUN;
    return;
  }
  // OSC_RUN
  if (!s_armed) {
    if ((int32_t)(now - oscArmMs_) >= 0) s_armed = true;
    return;
  }
  if (s_nPeriods >= OSC_MEASURE_PERIODS && s_nHigh >= OSC_MEASURE_PERIODS) {
    finishOsc(true);
  } else if (now - oscT0_ > 4000) {
    finishOsc(false);
  }
}

void ServoOut::finishOsc(bool complete) {
  detachInterrupt(digitalPinToInterrupt(CAL_PIN));
  s_armed = false;
  writeChannel(oscCh_, 0, FULL_OFF);
  oscState_ = OSC_IDLE;

  noInterrupts();
  const uint32_t nP = s_nPeriods;
  const uint32_t nH = s_nHigh;
  const uint32_t span = s_lastRise - s_firstRise;
  const uint32_t sumH = s_sumHigh;
  interrupts();

  if (nP < 5 || nH < 5) {
    Log.printf_P(PSTR("oscmeasure: only %lu pulses seen on D5 (GPIO14). Unplug the servo from ch %u and "
                      "connect that channel's signal pin to D5 with a jumper.\n"),
                 (unsigned long)nP, (unsigned)oscCh_);
    return;
  }

  const double mhz = (double)ESP.getCpuFreqMHz();
  const double periodUs = (double)span / (double)nP / mhz;
  const double highUs = (double)sumH / (double)nH / mhz;
  const double psc = (double)prescale_ + 1.0;
  const double oscP = 4096.0 * psc * 1e6 / periodUs;          // 由周期算（更准）
  const double oscH = (double)oscTicks_ * psc * 1e6 / highUs;  // 由脉宽算（交叉核对）

  Log.printf_P(PSTR("oscmeasure ch %u: %lu periods (%s), period %.2f us = %.3f Hz, pulse %.2f us for %u ticks\n"),
               (unsigned)oscCh_, (unsigned long)nP, complete ? "complete" : "timeout", periodUs, 1e6 / periodUs,
               highUs, (unsigned)oscTicks_);
  Log.printf_P(PSTR("  oscillator: %.0f Hz from period, %.0f Hz from pulse width (current setting %lu Hz)\n"),
               oscP, oscH, (unsigned long)cal_.osc_hz);

  const bool plausible = periodUs > 15000.0 && periodUs < 25000.0 && highUs > 900.0 && highUs < 2500.0 &&
                         fabs(oscP - oscH) < 0.02 * oscP && oscP >= (double)PCA_OSC_MIN_HZ &&
                         oscP <= (double)PCA_OSC_MAX_HZ;
  if (!plausible) {
    Log.println(F("  result rejected as implausible (check the jumper and GND); nothing changed"));
  } else {
    cal_.osc_hz = (uint32_t)lround(oscP);
    applyOsc();
    Log.printf_P(PSTR("  PCA_OSC_HZ = %lu applied in RAM (prescale %u, PWM %.3f Hz); 'save' stores it\n"),
                 (unsigned long)cal_.osc_hz, (unsigned)prescale_, (double)pwmHz());
  }
  Log.println(F("  servos stay relaxed: remove the jumper, plug the servo back, then 'hold'"));
}
