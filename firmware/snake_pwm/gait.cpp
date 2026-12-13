#include "gait.h"

#include <math.h>

#include "app_state.h"
#include "console.h"
#include "servo_out.h"

Gait gait;

namespace {

constexpr float TWO_PI_F = 6.28318531f;
constexpr float SETTLE_VEL_TOL = 5.0f;   // 回起始姿态：速度也要降到这个以下（度/秒）
constexpr float OMEGA_SLEW = TWO_PI_F * FREQ_SLEW_PER_S / PERIOD_AT_FREQ1_S;   // rad/s²

// 蜿蜒的总预算：波 + 所有渐变给关节的速度/加速度上限
constexpr float V_TOTAL = TOTAL_LIMIT_FRACTION * MAX_DEG_PER_S;
constexpr float A_TOTAL = TOTAL_LIMIT_FRACTION * MAX_DEG_PER_S2;
// 启停包络（0..1）的速度/加速度：满程渐变用 RAMP_S（或 REVERSE_RAMP_S）秒，
// 梯形速度：加速、匀速、减速各占 1/3，峰值斜率 1.5/T（和 smoothstep 一样），加速度 4.5/T²。
constexpr float ENV_V_FLOOR = 0.3f;     // 速度余量用完时包络的最低速度上限（1/s），保证总能停下来
constexpr float ENV_A_FLOOR = 0.5f;     // 包络加速度的下限（1/s²）
constexpr float ENV_ACC_SHARE = 0.7f;   // 满振幅时剩下的加速度余量，给包络用的比例（其余留给交叉项和偏置）

inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

inline float approach(float cur, float target, float maxStep) {
  if (target > cur + maxStep) return cur + maxStep;
  if (target < cur - maxStep) return cur - maxStep;
  return target;
}

// 二阶渐变（刹车速度 brakeSpeed() 在 servo_out.h，和限速器的软限位共用）：x 以速度 v 走向 target，|v| ≤ vmax、|dv/dt| ≤ amax。
// 速度连续（开始、结束、中途改目标都不跳），到点不冲过头；vmax 变小时速度按 amax 降下来。
void slew2(float& x, float& v, float target, float vmax, float amax, float dt) {
  const float e = target - x;
  float vDes = fminf(fmaxf(vmax, 0.0f), brakeSpeed(fabsf(e), amax, dt));
  if (e < 0.0f) vDes = -vDes;
  v = approach(v, vDes, amax * dt);
  const float nx = x + v * dt;
  if ((target - nx) * e <= 0.0f && fabsf(v) <= 1.5f * amax * dt) {   // 到点，速度已经很小：停在目标上
    x = target;
    v = 0.0f;
  } else {
    x = nx;
  }
}

// 停住：速度按 amax 降到 0，位置停在哪算哪
void slewStop(float& x, float& v, float amax, float dt) {
  v = approach(v, 0.0f, amax * dt);
  x += v * dt;
}

// ---------------------------------------------------------------------
// 原版的伸缩动作（concertina_motion）。原版角度 = a + b·phi，phi = 0..90，
// 每度 delay 5 或 30 ms，每段后 delay(100)。even/odd 两套交替。
// 注意舵机 2 和 8 在伸缩里从不动（原版如此）。
// ---------------------------------------------------------------------
constexpr KfSeg CONC_EVEN[4] = {
    {5, 90, 100, 6, {{11, 90, -1}, {10, 90, 1}, {9, 90, 1}, {7, 90, -1}, {6, 90, -1}, {5, 90, 1}}},
    {30, 90, 100, 5, {{5, 180, -1}, {4, 90, 1}, {3, 90, 1}, {1, 90, -1}, {0, 90, -1}}},
    {5, 90, 100, 6, {{5, 90, -1}, {6, 0, 1}, {7, 0, 1}, {9, 180, -1}, {10, 180, -1}, {11, 0, 1}}},
    {5, 90, 100, 5, {{0, 180, -1}, {1, 180, -1}, {3, 0, 1}, {4, 0, 1}, {5, 10, 1}}},
};
constexpr KfSeg CONC_ODD[4] = {
    {5, 90, 100, 6, {{11, 90, 1}, {10, 90, -1}, {9, 90, -1}, {7, 90, 1}, {6, 90, 1}, {5, 90, -1}}},
    {30, 90, 100, 5, {{5, 0, 1}, {4, 90, -1}, {3, 90, -1}, {1, 90, 1}, {0, 90, 1}}},
    {5, 90, 100, 6, {{5, 90, 1}, {6, 180, -1}, {7, 180, -1}, {9, 0, 1}, {10, 0, 1}, {11, 180, -1}}},
    {5, 90, 100, 5, {{0, 0, 1}, {1, 0, 1}, {3, 180, -1}, {4, 180, -1}, {5, 180, -1}}},
};

// 原版的尺蠖动作（inchworm_motion）：先一段起步（舵机 0、1、2，phi = 0..89，10 ms/度），
// 然后 i = 0..8 各一段（10 ms/度），每段后 delay(1000 / speed)。
constexpr KfSeg INCH_FIRST = {10, 89, 0, 3, {{0, 90, -1}, {1, 90, -1}, {2, 90, 1}}};
constexpr uint8_t INCH_MAIN_SEGS = N_SERVOS - 3;   // i = 0..8

KfSeg inchSeg(uint8_t i) {
  KfSeg s = {10, 89, 0, 0, {}};
  if (i > 0) s.mv[s.nMoves++] = {(uint8_t)(i - 1), 180, -1};
  s.mv[s.nMoves++] = {i, 0, 2};
  s.mv[s.nMoves++] = {(uint8_t)(i + 2), 180, -2};
  s.mv[s.nMoves++] = {(uint8_t)(i + 3), 90, 1};
  return s;
}

// 梯形速度整形：D 度的扫动放进不短于 T0 的时间里，峰值速度 ≤ V、加速度 ≤ A。
// 输出总时间 T 和加（减）速时间 ta。T0 够长时 T = T0（原版节奏不变）。
void shapeSweep(float D, float T0, float V, float A, float& T, float& ta) {
  if (T0 < 0.001f) T0 = 0.001f;
  if (!(D > 0.01f)) {
    T = T0;
    ta = 0.0f;
    return;
  }
  float taMin;
  float tMin;
  if (D >= V * V / A) {
    taMin = V / A;
    tMin = D / V + taMin;
  } else {
    taMin = sqrtf(D / A);
    tMin = 2.0f * taMin;
  }
  if (T0 <= tMin) {
    T = tMin;
    ta = taMin;
    return;
  }
  T = T0;
  const float disc = T0 * T0 - 4.0f * D / A;
  ta = 0.5f * (T0 - sqrtf(disc > 0.0f ? disc : 0.0f));
  if (ta > 0.5f * T0) ta = 0.5f * T0;
}

// 梯形速度下的归一化进度 0..1
float sweepProgress(float t, float T, float ta) {
  if (t <= 0.0f) return 0.0f;
  if (t >= T) return 1.0f;
  if (ta <= 0.0f) return t / T;
  const float vp = 1.0f / (T - ta);
  const float an = vp / ta;
  if (t < ta) return 0.5f * an * t * t;
  if (t <= T - ta) return 0.5f * vp * ta + vp * (t - ta);
  const float r = T - t;
  return 1.0f - 0.5f * an * r * r;
}

}  // namespace

// ---------------------------------------------------------------------
// 总控
// ---------------------------------------------------------------------
void Gait::begin() {
  doReset();
  seenReset_ = g_cmd.resetSeq;
}

void Gait::doReset() {
  phase_ = PH_IDLE;
  active_ = MOTION_NONE;
  lastWant_ = MOTION_NONE;
  for (uint8_t i = 0; i < N_SERVOS; ++i) hold_[i] = 0.0f;
  theta_ = 0.0f;
  omega_ = 0.0f;
  run_ = 1.0f;
  ampS_ = DEFAULT_AMP;
  wlS_ = DEFAULT_WL;
  offS_ = 0.0f;
  env_ = 0.0f;
  ampV_ = wlV_ = offV_ = envV_ = 0.0f;
  dirS_ = -1;
  revUp_ = false;
  limited_ = false;
  undMode_ = UND_END;
  kfIdx_ = 0;
  concEven_ = true;
  kfT_ = 0.0f;
}

void Gait::onRelax() {
  phase_ = PH_IDLE;
  active_ = MOTION_NONE;
  for (uint8_t i = 0; i < N_SERVOS; ++i) {
    hold_[i] = 0.0f;
    last_[i] = 0.0f;
  }
  env_ = 0.0f;
  ampV_ = wlV_ = offV_ = envV_ = 0.0f;
  run_ = 1.0f;
  revUp_ = false;
  limited_ = false;
  undMode_ = UND_END;
}

bool Gait::setTest(uint8_t i, float deg) {
  if (i >= N_SERVOS || !servoOut.isEnabled(i)) return false;   // 使能只走依次上电（'hold'）
  if (g_cmd.running && g_cmd.motion <= MOTION_INCHWORM) return false;
  if (phase_ != PH_IDLE) {   // 停住的动作：以当前姿态为保持姿态
    for (uint8_t j = 0; j < N_SERVOS; ++j) hold_[j] = last_[j];
    phase_ = PH_IDLE;
    active_ = MOTION_NONE;
    env_ = 0.0f;
    envV_ = 0.0f;
  }
  hold_[i] = servoOut.clampDeg(i, deg);
  return true;
}

void Gait::beginSettle(uint8_t m) {
  active_ = m;
  phase_ = PH_SETTLE;
  settleT_ = 0.0f;
  Log.printf_P(PSTR("%s: moving to start pose\n"), motionName(m));
}

void Gait::beginRun(uint8_t m) {
  active_ = m;
  phase_ = PH_RUN;
  if (m == MOTION_UNDULATED) {
    initUndulation();
  } else {
    for (uint8_t i = 0; i < N_SERVOS; ++i) kfPose_[i] = 0.0f;
    kfIdx_ = 0;
    concEven_ = true;
    kfRun_ = 1.0f;
    kfBeginSeg();
  }
  Log.printf_P(PSTR("%s: start\n"), motionName(m));
}

// 起始姿态：蜿蜒 = 全部关节等于偏置；伸缩/尺蠖 = 直（原版也是从复位后的直线开始）
void Gait::settlePose(uint8_t m, float offsetCmd, float* q) const {
  const float v = (m == MOTION_UNDULATED) ? clampf(offsetCmd, OFFSET_MIN, OFFSET_MAX) : 0.0f;
  for (uint8_t i = 0; i < N_SERVOS; ++i) q[i] = servoOut.clampDeg(i, v);
}

bool Gait::settled(const float* pose) const {
  const float* p = servoOut.positions();
  const float* v = servoOut.velocities();
  for (uint8_t i = 0; i < N_SERVOS; ++i) {
    if (fabsf(p[i] - pose[i]) > SETTLE_TOL_DEG || fabsf(v[i]) > SETTLE_VEL_TOL) return false;
  }
  return true;
}

void Gait::step(float dt, float* q, float& vmax) {
  if (!(dt > 0.0f)) dt = 0.0f;

  const uint32_t rs = g_cmd.resetSeq;
  if (rs != seenReset_) {
    seenReset_ = rs;
    doReset();
    Log.println(F("reset: parameters to defaults, moving back to straight"));
  }

  // 命令快照（HTTP 回调随时可能改 g_cmd；这一拍只用这一份）
  const uint8_t motion = g_cmd.motion;
  bool running = g_cmd.running;
  cDir_ = g_cmd.direction;
  cAmp_ = g_cmd.amp;
  cFreq_ = g_cmd.freq;
  cWl_ = g_cmd.wl;
  cOff_ = g_cmd.offset;
  cSpeed_ = g_cmd.speed;
  if (cWl_ != wlSeen_) {   // 新的波长命令：小于 WL_GAIT_MIN 时照收，蜿蜒按 WL_GAIT_MIN 走，打印一次
    wlSeen_ = cWl_;
    if (cWl_ < WL_GAIT_MIN) {
      Log.printf_P(PSTR("wl %.6g is below %.1f: undulation uses wl %.1f (all joints in phase would draw more "
                        "than the UBEC's 10 A; see WL_GAIT_MIN)\n"),
                   (double)cWl_, (double)WL_GAIT_MIN, (double)WL_GAIT_MIN);
    }
  }
  if (running && motion > MOTION_INCHWORM) {   // 同原版：没有选动作时 start 无效
    g_cmd.running = false;
    running = false;
  }
  const uint8_t want = running ? motion : (uint8_t)MOTION_NONE;
  lastWant_ = want;
  vmax = POSE_DEG_PER_S;

  if (!servoOut.ready()) {
    // 依次上电中 / 已放松 / 正在测振荡器：不跑动作，只输出保持姿态
    if (phase_ != PH_IDLE) {
      for (uint8_t i = 0; i < N_SERVOS; ++i) hold_[i] = last_[i];
      phase_ = PH_IDLE;
      active_ = MOTION_NONE;
    }
    for (uint8_t i = 0; i < N_SERVOS; ++i) q[i] = last_[i] = hold_[i];
    return;
  }

  // ---- 状态转换 ----
  switch (phase_) {
    case PH_IDLE:
      if (want != MOTION_NONE) beginSettle(want);
      break;
    case PH_SETTLE:
      if (want == MOTION_NONE) {   // 回起始姿态途中被停止：停在当前位置
        const float* p = servoOut.positions();
        for (uint8_t i = 0; i < N_SERVOS; ++i) hold_[i] = p[i];
        phase_ = PH_IDLE;
        active_ = MOTION_NONE;
        Log.println(F("stopped"));
      } else if (want != active_) {
        beginSettle(want);
      }
      break;
    case PH_RUN:
      // 换动作：蜿蜒先把振幅降到 0 再走；伸缩/尺蠖直接以低速回起始姿态
      if (want != MOTION_NONE && want != active_ && (active_ != MOTION_UNDULATED || env_ <= 0.0f)) {
        beginSettle(want);
      }
      break;
  }

  // ---- 目标角 ----
  switch (phase_) {
    case PH_IDLE:
      for (uint8_t i = 0; i < N_SERVOS; ++i) q[i] = hold_[i];
      break;
    case PH_SETTLE:
      settlePose(active_, cOff_, q);
      settleT_ += dt;
      if (settled(q) || settleT_ * 1000.0f >= (float)SETTLE_TIMEOUT_MS) beginRun(active_);
      break;
    case PH_RUN:
      if (active_ == MOTION_UNDULATED) {
        vmax = MAX_DEG_PER_S;
        const UndMode m = (want == MOTION_UNDULATED) ? UND_RUN : (want == MOTION_NONE ? UND_PAUSE : UND_END);
        stepUndulation(dt, m, q);
      } else {
        // 伸缩/尺蠖：扫动按 KF_LIMIT_FRACTION 整形；段开头原版的跳变由限速器接住，速度也按这个比例封顶
        vmax = KF_LIMIT_FRACTION * MAX_DEG_PER_S;
        stepKeyframes(dt, want == active_);   // Stop：KF_STOP_RAMP_S 内平稳停在当前姿态，Start 后接着走
        for (uint8_t i = 0; i < N_SERVOS; ++i) q[i] = kfPose_[i];
      }
      break;
  }
  for (uint8_t i = 0; i < N_SERVOS; ++i) last_[i] = q[i];
}

// ---------------------------------------------------------------------
// 蜿蜒：angle_j = offset + A · sin(dir · θ + wl · j · 2π/(N-1))，θ 以 run·ω 增长，ω = 2π·freq/PERIOD_AT_FREQ1_S
// （wl 是实际波长，不小于 WL_GAIT_MIN；命令里的 wl 可以是 0–3）
//
// 关节 j 的速度 = 偏置速度 + S·sin(...) + C·cos(...)：
//   S = 振幅变化 + 包络变化（A·env 的导数），C = A·env × 相位速度（波本身 + 波长变化，关节 11 最大）。
// 所以 |关节速度| ≤ |偏置速度| + sqrt(S² + C²)。波本身最多用 WAVE_LIMIT_FRACTION 的限速（自动降频），
// 渐变按"包络 > 偏置 > 波长"的顺序分剩下的余量，合起来不超过 TOTAL_LIMIT_FRACTION。
// 所有渐变都是二阶的（速度连续），所以关节速度没有台阶，限速器不用削波形。
// ---------------------------------------------------------------------
void Gait::initUndulation() {
  const float vLim = WAVE_LIMIT_FRACTION * MAX_DEG_PER_S;
  const float aLim = WAVE_LIMIT_FRACTION * MAX_DEG_PER_S2;
  const float amp = clampf(cAmp_, 1.0f, AMP_MAX);
  const float wReq = TWO_PI_F * clampf(cFreq_, FREQ_MIN, FREQ_MAX) / PERIOD_AT_FREQ1_S;
  const float wLim = fminf(vLim / amp, sqrtf(aLim / amp));
  omega_ = fminf(wReq, wLim);
  run_ = 1.0f;
  ampS_ = amp;
  wlS_ = clampf(cWl_, WL_GAIT_MIN, WL_MAX);   // 命令 0–3，动作不小于 WL_GAIT_MIN（见 config.h）
  offS_ = clampf(cOff_, OFFSET_MIN, OFFSET_MAX);
  env_ = 0.0f;
  ampV_ = wlV_ = offV_ = envV_ = 0.0f;
  revUp_ = false;
  limited_ = false;
  dirS_ = (cDir_ == DIR_FORWARD) ? 1 : -1;
  theta_ = 0.0f;
}

void Gait::stepUndulation(float dt, UndMode mode, float* q) {
  const float vLim = WAVE_LIMIT_FRACTION * MAX_DEG_PER_S;
  const float aLim = WAVE_LIMIT_FRACTION * MAX_DEG_PER_S2;
  const int8_t wantSign = (cDir_ == DIR_FORWARD) ? 1 : -1;   // 未选方向时同原版走"后退"公式
  const float ampCmd = clampf(cAmp_, 1.0f, AMP_MAX);
  const bool run = mode == UND_RUN;
  const bool freeze = mode == UND_PAUSE && UNDULATION_STOP_FREEZE;   // Stop：原地停住
  undMode_ = mode;

  // 1. 频率：保证 A·ω ≤ vLim、A·ω² ≤ aLim。A 取命令振幅和当前振幅里较大的，
  //    所以加大振幅时先降频、后升振幅；减小振幅时先降振幅、后升频。波形不削顶，只变慢。
  //    波长正在变时只用上限的 WL_CHANGE_WAVE_SHARE，给波长变化留出余量（见第 6 步）。
  //    波长目标不小于 WL_GAIT_MIN：命令小于它时按它走（12 个关节同相时电流太大，见 config.h）。
  const float wlTgt = clampf(cWl_, WL_GAIT_MIN, WL_MAX);
  const bool wlBusy = !freeze && (wlV_ != 0.0f || fabsf(wlTgt - wlS_) > 0.001f);
  const float aHi = fmaxf(ampCmd, ampS_);
  const float wLim = (wlBusy ? WL_CHANGE_WAVE_SHARE : 1.0f) * fminf(vLim / aHi, sqrtf(aLim / aHi));
  const float wReq = TWO_PI_F * clampf(cFreq_, FREQ_MIN, FREQ_MAX) / PERIOD_AT_FREQ1_S;
  const bool lim = wReq > wLim * 1.0001f;
  if (lim && run && !limited_) {
    ++limitEvents_;
    Log.printf_P(PSTR("undulation: freq %.2f at amp %.0f would need %.0f deg/s; period stretched to %.2f s%s\n"),
                 (double)cFreq_, (double)ampCmd, (double)(ampCmd * wReq), (double)(TWO_PI_F / wLim),
                 wlBusy ? " while the wavelength changes" : "");
  }
  limited_ = lim && run;
  omega_ = approach(omega_, lim ? wLim : wReq, OMEGA_SLEW * dt);
  if (omega_ < 0.01f) omega_ = 0.01f;

  // 2. 行进速度系数：停住模式下 Stop 让波在 RAMP_S 内慢到 0，Start 再快起来（相位速度连续）
  if (freeze) {
    run_ = approach(run_, 0.0f, dt / RAMP_S);
  } else if (mode != UND_END) {
    run_ = approach(run_, 1.0f, dt / RAMP_S);
  }
  const float w = run_ * omega_ + TWO_PI_F * fabsf(wlV_);   // 关节 11 的相位速度上限

  // 3. 振幅：渐变到命令值，但不超过当前频率允许的值
  if (freeze) {
    slewStop(ampS_, ampV_, AMP_ACC_DEG_PER_S2, dt);
  } else {
    const float aSpeed = fminf(vLim / omega_, aLim / (omega_ * omega_));
    slew2(ampS_, ampV_, fminf(ampCmd, aSpeed), AMP_SLEW_DEG_PER_S, AMP_ACC_DEG_PER_S2, dt);
    if (ampS_ > aSpeed) {
      ampS_ = aSpeed;
      if (ampV_ > 0.0f) ampV_ = 0.0f;
    }
  }

  // 4. 启停包络：余量先给它（停下来最要紧）
  stepEnvelope(dt, mode, wantSign, V_TOTAL - fabsf(offV_), w);

  // 5. 偏置（摇杆转向）：用包络和波剩下的速度余量
  const float s = fabsf(ampV_) * env_ + ampS_ * fabsf(envV_);
  const float c = ampS_ * env_ * w;
  const float offTgt = clampf(cOff_, OFFSET_MIN, OFFSET_MAX);
  if (freeze) {
    slewStop(offS_, offV_, OFFSET_ACC_DEG_PER_S2, dt);
  } else {
    const float offVmax = clampf(V_TOTAL - sqrtf(s * s + c * c), 0.0f, OFFSET_SLEW_DEG_PER_S);
    slew2(offS_, offV_, offTgt, offVmax, OFFSET_ACC_DEG_PER_S2, dt);
  }

  // 6. 波长：再剩下的余量。关节 11 的相位速度是 run·ω + 2π·dwl/dt，速度（A·相位速度）和
  //    加速度（A·相位速度²）都要在预算内。振幅按马上可能到的最大值 aB 算（运行中包络会到 1、
  //    振幅会到命令值），所以启动、加大振幅时波长不会先把余量用掉。
  //    偏置还没走到目标时，先给偏置留够它的满速度。
  if (freeze) {
    slewStop(wlS_, wlV_, WL_ACC_PER_S2, dt);
  } else {
    const bool offBusy = offV_ != 0.0f || fabsf(offTgt - offS_) > 0.001f;
    const float offUse = offBusy ? fmaxf(fabsf(offV_), OFFSET_SLEW_DEG_PER_S) : 0.0f;
    const float aB = fmaxf(ampS_, ampCmd) * (run ? 1.0f : env_);
    float wlVmax = WL_SLEW_PER_S;
    if (aB > 0.5f) {
      const float rem = fmaxf(0.0f, V_TOTAL - offUse);
      const float wV = sqrtf(fmaxf(0.0f, rem * rem - s * s)) / aB;   // 速度允许的相位速度
      // 加速度里其他项：偏置、振幅的加速度，振幅变化 × 相位速度，波长和频率自身的加速
      const float aRes = (offBusy ? 1.5f * OFFSET_ACC_DEG_PER_S2 : 0.0f) + AMP_ACC_DEG_PER_S2 + 2.0f * s * w +
                         aB * (TWO_PI_F * WL_ACC_PER_S2 + OMEGA_SLEW);
      const float wA = sqrtf(fmaxf(0.0f, A_TOTAL - aRes) / aB);       // 加速度允许的相位速度
      wlVmax = clampf((fminf(wV, wA) - run_ * omega_) / TWO_PI_F, 0.0f, WL_SLEW_PER_S);
    }
    slew2(wlS_, wlV_, wlTgt, wlVmax, WL_ACC_PER_S2, dt);
  }

  // 7. 相位与目标角
  theta_ += run_ * omega_ * dt;
  if (theta_ >= TWO_PI_F) theta_ = fmodf(theta_, TWO_PI_F);
  const float sgn = (float)(dirS_ * UNDULATION_DIR_SIGN);
  const float k = wlS_ * TWO_PI_F / (float)(N_SERVOS - 1);
  const float aEff = ampS_ * env_;
  for (uint8_t j = 0; j < N_SERVOS; ++j) {
    q[j] = offS_ + aEff * sinf(sgn * theta_ + k * (float)j);
  }
}

// 启停包络 env（0..1，二阶）：启动 0->1、停止/换动作 1->0（RAMP_S）；
// 换向 = 降到 0、换方向、再升回（REVERSE_RAMP_S）。中途改主意时斜率连续，先减速再反向。
// rem：包络和波一起能用的速度；w：关节 11 的相位速度上限。
void Gait::stepEnvelope(float dt, UndMode mode, int8_t wantSign, float rem, float w) {
  const bool run = mode == UND_RUN;
  const bool freeze = mode == UND_PAUSE && UNDULATION_STOP_FREEZE;
  const bool wasMoving = env_ > 0.0f || envV_ != 0.0f;
  const bool reversing = run && dirS_ != wantSign;
  if (!run && !freeze) revUp_ = false;
  const float tgt = (run && !reversing) ? 1.0f : 0.0f;
  const float rampS = (reversing || revUp_) ? REVERSE_RAMP_S : RAMP_S;
  const float A = fmaxf(ampS_, 1.0f);

  // 速度上限：包络项（sin 分量）和波（cos 分量）按平方和合起来不超过 rem。
  // cos 分量按这一拍结束时的包络估计（包络在涨时它也在涨）。
  const float envNext = fminf(1.0f, env_ + fabsf(envV_) * dt);
  const float cNext = A * envNext * w;
  const float sAvail = sqrtf(fmaxf(0.0f, rem * rem - cNext * cNext)) - fabsf(ampV_) * envNext;
  const float vCap = fminf(1.5f / rampS, fmaxf(ENV_V_FLOOR, sAvail / A));
  // 加速度上限：满振幅时波本身要 A·w²，剩下的余量给包络 ENV_ACC_SHARE
  const float aCap = fminf(4.5f / (rampS * rampS), fmaxf(ENV_A_FLOOR, ENV_ACC_SHARE * (A_TOTAL - A * w * w) / A));

  float vDes = 0.0f;   // 停住模式下的 Stop：包络减速后停在当前值
  if (!freeze) {
    const float e = tgt - env_;
    vDes = fminf(vCap, brakeSpeed(fabsf(e), aCap, dt));
    if (e < 0.0f) vDes = -vDes;
  }
  // 减速时：朝 0 或 1 走、按 aCap 刹不住（只在 aCap 中途变小时出现）就用刚好在边界停住的减速度
  float a = aCap;
  if ((envV_ > 0.0f && vDes < envV_) || (envV_ < 0.0f && vDes > envV_)) {
    const float dist = (envV_ > 0.0f) ? (1.0f - env_) : env_;
    if (dist > 1e-4f) a = fmaxf(a, envV_ * envV_ / (2.0f * dist));
  }
  envV_ = approach(envV_, vDes, a * dt);
  float ne = env_ + envV_ * dt;
  if (!freeze && (tgt - ne) * (tgt - env_) <= 0.0f && fabsf(envV_) <= 1.5f * a * dt) {
    ne = tgt;   // 到点
    envV_ = 0.0f;
  }
  if (ne <= 0.0f) {
    ne = 0.0f;
    if (envV_ < 0.0f) envV_ = 0.0f;
  } else if (ne >= 1.0f) {
    ne = 1.0f;
    if (envV_ > 0.0f) envV_ = 0.0f;
  }
  env_ = ne;
  if (reversing && env_ <= 0.0f && envV_ == 0.0f) {   // 振幅为 0 时换方向，没有跳变
    dirS_ = wantSign;
    revUp_ = wasMoving;
  }
  if (env_ >= 1.0f) revUp_ = false;
}

// ---------------------------------------------------------------------
// 伸缩 / 尺蠖：非阻塞关键帧
// ---------------------------------------------------------------------
uint8_t Gait::kfSegCount() const {
  return (active_ == MOTION_CONCERTINA) ? 4 : (uint8_t)(1 + INCH_MAIN_SEGS);
}

void Gait::kfLoadSeg() {
  if (active_ == MOTION_CONCERTINA) {
    seg_ = concEven_ ? CONC_EVEN[kfIdx_ & 3] : CONC_ODD[kfIdx_ & 3];
  } else if (kfIdx_ == 0) {
    seg_ = INCH_FIRST;
  } else {
    seg_ = inchSeg((uint8_t)(kfIdx_ - 1));
  }
}

void Gait::kfBeginSeg() {
  kfLoadSeg();
  const float msEff = (float)seg_.msPerStep + (float)seg_.nMoves * KF_WRITE_MS;
  const float t0 = (float)seg_.lastPhi * msEff * 0.001f;
  float d = 0.0f;
  for (uint8_t k = 0; k < seg_.nMoves; ++k) {
    const KfMove& m = seg_.mv[k];
    kfStart_[k] = servoOut.clampDeg(m.servo, (float)(m.a - 90));
    kfEnd_[k] = servoOut.clampDeg(m.servo, (float)(m.a - 90 + m.b * (int)seg_.lastPhi));
    d = fmaxf(d, fabsf(kfEnd_[k] - kfStart_[k]));
    kfPose_[m.servo] = kfStart_[k];   // 原版在段开头直接写起点（可能是跳变，由限速器接住）
  }
  shapeSweep(d, t0, KF_LIMIT_FRACTION * MAX_DEG_PER_S, KF_LIMIT_FRACTION * MAX_DEG_PER_S2, kfSweepT_, kfTa_);
  kfHoldT_ = msEff * 0.001f;   // 原版最后一步写完后还 delay 一次
  kfT_ = 0.0f;
}

void Gait::kfFinishSeg() {
  for (uint8_t k = 0; k < seg_.nMoves; ++k) kfPose_[seg_.mv[k].servo] = kfEnd_[k];
  ++kfIdx_;
  if (kfIdx_ >= kfSegCount()) {
    kfIdx_ = 0;
    if (active_ == MOTION_CONCERTINA) concEven_ = !concEven_;   // 原版 even/odd 交替
  }
}

float Gait::kfPauseS() const {
  if (active_ == MOTION_INCHWORM) {
    if (kfIdx_ == 0) return 0.0f;   // 起步段后原版没有停顿
    return 1.0f / clampf(cSpeed_, SPEED_MIN, SPEED_MAX);   // delay(1000 / speed)，随时生效
  }
  return (float)seg_.pauseMs * 0.001f;
}

void Gait::stepKeyframes(float dt, bool run) {
  // Stop：关键帧的时钟在 KF_STOP_RAMP_S 内慢到 0（舵机平稳减速后停住），Start 再快起来
  kfRun_ = approach(kfRun_, run ? 1.0f : 0.0f, dt / KF_STOP_RAMP_S);
  if (kfRun_ > 0.0f) {
    kfT_ += kfRun_ * dt;
    for (uint8_t guard = 0; guard < 4; ++guard) {
      const float total = kfSweepT_ + kfHoldT_ + kfPauseS();
      if (kfT_ < total) break;
      kfT_ -= total;
      kfFinishSeg();
      kfBeginSeg();
    }
  }
  const float s = sweepProgress(kfT_, kfSweepT_, kfTa_);
  for (uint8_t k = 0; k < seg_.nMoves; ++k) {
    kfPose_[seg_.mv[k].servo] = kfStart_[k] + (kfEnd_[k] - kfStart_[k]) * s;
  }
}

// ---------------------------------------------------------------------
// 状态
// ---------------------------------------------------------------------
float Gait::effPeriodS() const {
  if (phase_ != PH_RUN || active_ != MOTION_UNDULATED || !(omega_ > 0.0f)) return 0.0f;
  return TWO_PI_F / omega_;
}

float Gait::effFreq() const {
  const float p = effPeriodS();
  return p > 0.0f ? PERIOD_AT_FREQ1_S / p : 0.0f;
}

float Gait::ampEff() const {
  if (phase_ != PH_RUN || active_ != MOTION_UNDULATED) return 0.0f;
  return ampS_ * env_;
}

const char* Gait::stateName() const {
  if (phase_ == PH_IDLE) return "idle";
  if (phase_ == PH_SETTLE) return "settle";
  if (active_ == MOTION_UNDULATED) {
    switch (undMode_) {
      case UND_RUN: {
        const int8_t wantSign = (cDir_ == DIR_FORWARD) ? 1 : -1;
        if (revUp_ || dirS_ != wantSign) return "reverse";
        return (env_ >= 1.0f && run_ >= 1.0f) ? "run" : "ramp-up";
      }
      case UND_PAUSE:
        if (UNDULATION_STOP_FREEZE) return run_ > 0.0f ? "pausing" : "paused";
        return env_ > 0.0f ? "ramp-down" : "stopped";
      default:
        return "ramp-down";   // 换动作：振幅降到 0 后回起始姿态
    }
  }
  return lastWant_ == active_ ? "run" : "paused";
}
