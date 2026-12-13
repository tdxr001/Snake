// =====================================================================
// gait.h —— 动作发生器：蜿蜒（正弦）、伸缩、尺蠖、回直/保持
//
// 每拍（50 Hz）由 loop() 调用一次 step()：读命令区（app_state.h），
// 按真实经过的时间算出 12 个关节的目标角（度，0 = 直），
// 再交给 servo_out 的限速器。这里不碰 I2C。主循环卡住过时 loop() 只让动作走一拍。
// =====================================================================
#pragma once
#include <Arduino.h>
#include "config.h"

// 关键帧：原版的一个 for(phi) 循环 = 一段。段内各舵机的原版角度 = a + b * phi
struct KfMove {
  uint8_t servo;
  int16_t a;   // 原版角度刻度 0..180，90 = 直
  int8_t b;
};
struct KfSeg {
  uint8_t msPerStep;   // 原版每度的 delay（ms）
  uint8_t lastPhi;     // 原版循环 phi = 0..lastPhi
  uint8_t pauseMs;     // 段后停顿（伸缩 100 ms；尺蠖主段另按 1000/speed）
  uint8_t nMoves;
  KfMove mv[6];
};

class Gait {
 public:
  void begin();
  // dt：距上一拍的时间（秒，最多 1.5 拍）。targets：输出 12 个目标角。vmax：本拍的限速
  void step(float dt, float* targets, float& vmax);
  // 输出被放松（relax、oscmeasure、PCA 复位）：动作中止，保持姿态清零（重新上电时在中位）
  void onRelax();
  // 'test'：停止状态下把舵机 i 的保持角设成 deg。正在跑动作、或舵机 i 没使能时返回 false
  // （这里不使能舵机：使能只走依次上电）
  bool setTest(uint8_t i, float deg);

  // ---- 状态（/status、串口）----
  bool idle() const { return phase_ == PH_IDLE; }   // 没有动作（暂停着的动作不算 idle）
  const char* stateName() const;
  uint8_t activeMotion() const { return active_; }   // Motion
  bool periodLimited() const { return limited_; }
  uint32_t periodLimitEvents() const { return limitEvents_; }
  float effPeriodS() const;      // 蜿蜒周期（秒，按当前 ω），没在蜿蜒时为 0
  float effFreq() const;         // 对应的 freq 值（PERIOD_AT_FREQ1_S / 周期）
  float ampEff() const;          // 实际振幅（含启停包络）
  float wlEff() const { return wlS_; }   // 实际波长：不小于 WL_GAIT_MIN（命令 g_cmd.wl 可以是 0–3）
  float offsetEff() const { return offS_; }
  float envelope() const { return env_; }
  float runFactor() const { return run_; }   // 波的行进速度系数：1 = 正常，0 = 停住（Stop）
  int8_t waveDir() const { return dirS_; }
  uint8_t kfSegment() const { return kfIdx_; }
  bool concertinaEven() const { return concEven_; }
  const float* targets() const { return last_; }

 private:
  enum Phase : uint8_t { PH_IDLE, PH_SETTLE, PH_RUN };
  // 蜿蜒这一拍要做什么：跑 / Stop（停住或降振幅，见 UNDULATION_STOP_FREEZE）/ 结束（换动作，振幅降到 0）
  enum UndMode : uint8_t { UND_RUN, UND_PAUSE, UND_END };

  void doReset();
  void beginSettle(uint8_t m);
  void beginRun(uint8_t m);
  void settlePose(uint8_t m, float offsetCmd, float* q) const;
  bool settled(const float* pose) const;

  void stepUndulation(float dt, UndMode mode, float* q);
  void stepEnvelope(float dt, UndMode mode, int8_t wantSign, float rem, float c);
  void initUndulation();

  void stepKeyframes(float dt, bool run);
  void kfLoadSeg();
  void kfBeginSeg();
  void kfFinishSeg();
  float kfPauseS() const;
  uint8_t kfSegCount() const;

  Phase phase_ = PH_IDLE;
  uint8_t active_ = 3;       // MOTION_NONE
  uint8_t lastWant_ = 3;
  float hold_[N_SERVOS] = {};   // 停止时保持的姿态
  float last_[N_SERVOS] = {};   // 上一拍输出的目标
  float settleT_ = 0.0f;
  uint32_t seenReset_ = 0;

  // 命令快照（每拍开头从 g_cmd 读一次）
  uint8_t cDir_ = 2;
  float cAmp_ = DEFAULT_AMP, cFreq_ = DEFAULT_FREQ, cWl_ = DEFAULT_WL, cOff_ = DEFAULT_OFFSET,
        cSpeed_ = DEFAULT_SPEED_INCH;
  float wlSeen_ = DEFAULT_WL;   // 上一次看到的波长命令（小于 WL_GAIT_MIN 的新值只打印一次）

  // 蜿蜒。带 V 的是对应量的变化速度（每秒），二阶渐变用
  float theta_ = 0.0f;       // 时间相位（弧度）
  float omega_ = 0.0f;       // 角频率（rad/s），已按限速降过
  float run_ = 1.0f;         // 行进速度系数 0..1：相位按 run_·ω 前进
  float ampS_ = DEFAULT_AMP, ampV_ = 0.0f;   // 渐变后的振幅（度）
  float wlS_ = DEFAULT_WL, wlV_ = 0.0f;
  float offS_ = 0.0f, offV_ = 0.0f;
  float env_ = 0.0f, envV_ = 0.0f;           // 启停包络 0..1
  int8_t dirS_ = -1;         // 当前波的方向（+1 前进，-1 后退/未选）
  bool revUp_ = false;       // 换向后正在升回
  bool limited_ = false;
  uint8_t undMode_ = UND_END;
  uint32_t limitEvents_ = 0;

  // 关键帧（伸缩、尺蠖）
  KfSeg seg_ = {};
  uint8_t kfIdx_ = 0;
  bool concEven_ = true;
  float kfT_ = 0.0f;         // 段内时间（秒）
  float kfRun_ = 1.0f;       // 关键帧时钟的速度系数（Stop 时平稳降到 0）
  float kfSweepT_ = 0.0f;    // 扫动时间（整形后）
  float kfTa_ = 0.0f;        // 加/减速时间
  float kfHoldT_ = 0.0f;     // 扫完后原版最后一步的 delay
  float kfStart_[6] = {};
  float kfEnd_[6] = {};
  float kfPose_[N_SERVOS] = {};
};

extern Gait gait;
