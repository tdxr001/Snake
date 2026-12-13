// =====================================================================
// servo_out.h —— 输出级：PCA9685、标定、限速、依次上电、振荡器校准
//
// 只在 loop() 里调用（I2C 只在这里用）。
// =====================================================================
#pragma once
#include <Arduino.h>
#include <Adafruit_PWMServoDriver.h>
#include "config.h"

// 单个舵机的标定。关节角 deg（直 = 0）-> 脉宽 = centre_us + dir * us_per_deg * deg
struct ServoCal {
  float centre_us;    // 关节直时的脉宽
  float us_per_deg;   // 每度多少微秒（默认 2000/270 = 7.407）
  float min_deg;      // 软限位（相对中位）
  float max_deg;
  int8_t dir;         // +1 / -1：舵机装反了就改成 -1
  uint8_t reserved[3];
};

// 存进 EEPROM 的全部标定
struct CalData {
  uint32_t osc_hz;          // PCA9685 振荡器频率
  ServoCal s[N_SERVOS];
};

enum ChannelRole : uint8_t { CH_SERVO, CH_INJECT, CH_SPARE };
ChannelRole channelRole(uint8_t ch);
const char* channelRoleName(ChannelRole r);
int8_t servoOnChannel(uint8_t ch);   // 该通道上的舵机编号，没有返回 -1

// 离散时间的刹车速度：每拍速度减 a·dt，从这个速度开始正好在距离 d 处停下（最后一拍的速度约 a·dt）。
// 动作发生器的渐变用它
inline float brakeSpeed(float d, float a, float dt) {
  if (!(d > 0.0f) || !(a > 0.0f)) return 0.0f;
  const float adt = a * dt;
  if (!(adt > 0.0f)) return sqrtf(2.0f * a * d);
  return adt * (sqrtf(0.25f + 2.0f * d / (adt * dt)) - 0.5f);
}

// 限速器的软限位用的刹车速度：同样每拍减 b = a·dt，但最后一拍正好走到距离 d 处，不越过。
// 记 D = d / (b·dt)，m = 满足 m(m+1)/2 ≥ D 的最小整数，速度 = b·(D/m + (m-1)/2)：
// 走完这一拍，剩下的距离对应的速度正好少 b（最后一拍之后是 0）。D = m(m+1)/2 时和 brakeSpeed() 相同，其余时候略小。
// brakeSpeed() 在离限位不到 b·dt 时给的速度会越过限位，靠截断停下，那一拍的减速度略超 a
inline float limitBrakeSpeed(float d, float a, float dt) {
  if (!(d > 0.0f) || !(a > 0.0f) || !(dt > 0.0f)) return 0.0f;
  const float b = a * dt;
  const float D = d / (b * dt);
  const float m = fmaxf(1.0f, ceilf(sqrtf(0.25f + 2.0f * D) - 0.5f));
  return b * (D / m + 0.5f * (m - 1.0f));
}

class ServoOut {
 public:
  // 开机：I2C 400 kHz、16 路全关、PCA 初始化、读 EEPROM 标定
  bool begin();
  // 每次 loop 调用：振荡器测量状态机、每秒检查一次 PCA 是否掉电复位
  void service();
  // 每拍调用：依次上电
  void serviceStagger();
  // 每拍调用：软限位 -> 限速/限加速度 -> 换算脉宽 -> 写 12 路
  // vmax：本拍的速度上限（不超过 MAX_DEG_PER_S）；加速度上限总是 MAX_DEG_PER_S2
  void update(const float* targets, float dt, float vmax);
  // 主循环卡住过（两拍之间超过 1.5 拍）：速度清零，限速器从 pos_、从静止重新起步。
  // 超过 2 拍时 PCA 至少把 pos_ 重复输出了一个周期，舵机确实停过；1.5–2 拍时要看 PCA 周期的相位，
  // 不一定停过，没停过时这一下是一次急减速（见 README 10.1）
  void onStall();

  void relaxAll();                       // 所有舵机通道立刻全关
  // 依次使能（中位）；开了 V+ 检测时等 V+ 有电。已经在依次使能时不重新开始
  void startStagger(uint32_t delayMs);

  // ---- V+ 检测（config.h 的 VPLUS_SENSE；没开时 vplusOk() 总是 true）----
  static constexpr bool vplusSense() { return VPLUS_SENSE != 0; }
  bool vplusOk() const { return vplusOk_; }
  float vplusVolts() const { return vplusV_; }
  uint32_t vplusDrops() const { return vplusDrops_; }

  bool pcaOk() const { return pcaOk_; }
  bool measuring() const { return oscState_ != OSC_IDLE; }
  bool allEnabled() const { return enabled_ == allMask(); }
  bool anyEnabled() const { return enabled_ != 0; }
  bool ready() const { return pcaOk_ && allEnabled() && !measuring(); }
  bool isEnabled(uint8_t i) const { return i < N_SERVOS && (enabled_ & (1u << i)) != 0; }
  uint16_t enabledMask() const { return enabled_; }
  bool isMoving(uint8_t i) const;  // 舵机 i 使能着而且在动（|速度| > 1 °/s）
  bool anyMoving() const;          // 有使能着的舵机在动
  bool staggerActive() const { return staggerActive_; }
  uint32_t relaxCount() const { return relaxCount_; }

  // ---- 标定 ----
  const CalData& cal() const { return cal_; }
  // 改舵机 i 的标定：重算限位。中位、方向、每度微秒数变了时，把当前输出的脉宽换算成新标定下的角度，
  // 输出不跳；都没变时（例如只改限位）位置和速度保持
  void setCal(uint8_t i, const ServoCal& s);
  // 恢复 config.h 的默认值（只改内存，'save' 才写 EEPROM）。每个舵机都走 setCal()，标定没变的舵机不受影响。
  // 默认的振荡器频率和现在的不同、又有舵机使能着时拒绝（返回 false），见 setOscHz()
  bool setDefaults();
  bool save();                     // 写 EEPROM（带 magic/版本/CRC）
  // 改 PCA 振荡器频率。有舵机使能着时拒绝（返回 false）：换频率会让所有舵机的脉宽
  // 同时按 新/旧 的比例变（25 -> 26.5 MHz 时中位约 +90 us、+12°），setPWMFreq() 还会让 PCA 停振约 5 ms
  bool setOscHz(uint32_t hz);
  bool startOscMeasure(uint8_t ch);
  const char* calSource() const { return calSource_; }

  // ---- 换算与状态 ----
  float clampDeg(uint8_t i, float deg) const;
  float pulseForDeg(uint8_t i, float deg) const;
  float limitLo(uint8_t i) const { return lo_[i]; }
  float limitHi(uint8_t i) const { return hi_[i]; }
  const float* positions() const { return pos_; }
  const float* velocities() const { return vel_; }
  float pulseUs(uint8_t i) const { return pulseUs_[i]; }
  uint8_t prescale() const { return prescale_; }
  float pwmHz() const;
  uint16_t limitedMask() const { return limitedMask_; }
  uint32_t rateLimitEvents() const { return rlEvents_; }
  uint32_t rateLimitTicks() const { return rlTicks_; }
  uint32_t i2cErrors() const { return i2cErrors_; }
  uint32_t pcaResets() const { return pcaResets_; }
  uint32_t lastWriteUs() const { return lastWriteUs_; }
  uint32_t maxWriteUs() const { return maxWriteUs_; }

 private:
  enum OscState : uint8_t { OSC_IDLE, OSC_WAIT, OSC_RUN };
  struct Run {               // 通道号连续的一组舵机，一次 I2C 写完
    uint8_t firstCh;
    uint8_t count;
    uint8_t servo[7];
  };

  static constexpr uint16_t allMask() { return (uint16_t)((1u << N_SERVOS) - 1u); }

  bool initChip();
  void checkChip();
  void serviceVplus();
  void applyOsc();
  void dropOutputs();
  void enableServo(uint8_t i);     // 只由依次上电调用
  void buildRuns();
  void computeLimits(uint8_t i);
  void rebase(uint8_t i, const ServoCal& old);
  void updateTicksPerUs();
  void loadCal();
  bool writeServos();
  bool writeChannel(uint8_t ch, uint16_t on, uint16_t off);
  bool writeReg(uint8_t reg, uint8_t val);
  bool readReg(uint8_t reg, uint8_t& val);
  void serviceOsc();
  void finishOsc(bool complete);

  Adafruit_PWMServoDriver driver_{PCA_I2C_ADDR};
  CalData cal_ = {};
  char calSource_[48] = "defaults";

  bool pcaOk_ = false;
  bool bootInitDone_ = false;
  uint8_t checkFails_ = 0;
  uint8_t prescale_ = 0;
  float ticksPerUs_ = 4096.0f * SERVO_PWM_HZ / 1e6f;
  uint32_t nextCheckMs_ = 0;

  uint16_t enabled_ = 0;
  bool staggerActive_ = false;
  uint8_t staggerNext_ = 0;
  uint32_t staggerDueMs_ = 0;
  uint32_t lastEnableMs_ = 0;      // 上一次使能的时刻：任何两次使能至少隔 STARTUP_STAGGER_MS
  uint32_t relaxCount_ = 0;

  bool vplusOk_ = !VPLUS_SENSE;    // 不检测时当作一直有电
  float vplusV_ = 0.0f;
  uint32_t vplusDrops_ = 0;
  uint32_t vpNextMs_ = 0;
  uint32_t vpHighSinceMs_ = 0;
  bool vpHigh_ = false;
  uint8_t vpLowCount_ = 0;
  uint32_t vpWinStartMs_ = 0;
  uint8_t vpDropsInWin_ = 0;

  float pos_[N_SERVOS] = {};       // 限速后的关节角（度）= 实际发给舵机的角度
  float vel_[N_SERVOS] = {};       // 度/秒
  float lastTgt_[N_SERVOS] = {};   // 上一拍的目标（已限位）
  float lo_[N_SERVOS] = {};        // 有效限位 = 软限位 ∩ 硬脉宽限
  float hi_[N_SERVOS] = {};
  float pulseUs_[N_SERVOS] = {};
  uint16_t ticks_[N_SERVOS] = {};  // 0 = 全关
  uint16_t phase_[N_SERVOS] = {};

  uint16_t limitedMask_ = 0;
  uint32_t rlEvents_ = 0;
  uint32_t rlTicks_ = 0;
  uint32_t i2cErrors_ = 0;
  uint32_t pcaResets_ = 0;
  uint32_t lastWriteUs_ = 0;
  uint32_t maxWriteUs_ = 0;

  Run runs_[N_SERVOS] = {};
  uint8_t nRuns_ = 0;

  OscState oscState_ = OSC_IDLE;
  uint8_t oscCh_ = 0;
  uint16_t oscTicks_ = 0;
  uint32_t oscT0_ = 0;
  uint32_t oscArmMs_ = 0;
};

extern ServoOut servoOut;
