#include "app_state.h"
#include "config.h"

CommandBox g_cmd;

const char* motionName(uint8_t m) {
  switch (m) {
    case MOTION_UNDULATED:  return "undulated";
    case MOTION_CONCERTINA: return "concertina";
    case MOTION_INCHWORM:   return "inchworm";
    default:                return "none";
  }
}

const char* directionName(uint8_t d) {
  switch (d) {
    case DIR_FORWARD:  return "forward";
    case DIR_BACKWARD: return "backward";
    default:           return "none";
  }
}

static void setParamDefaults() {
  g_cmd.amp = DEFAULT_AMP;
  g_cmd.freq = DEFAULT_FREQ;
  g_cmd.wl = DEFAULT_WL;
  g_cmd.offset = DEFAULT_OFFSET;
  g_cmd.speed = DEFAULT_SPEED_INCH;
}

void cmdInit() {
  g_cmd.motion = MOTION_NONE;
  g_cmd.direction = DIR_NONE;
  g_cmd.running = false;
  setParamDefaults();
  g_cmd.resetSeq = 0;
  g_cmd.relaxSeq = 0;
  g_cmd.holdSeq = 0;
  g_cmd.httpCount = 0;
}

void cmdReset() {
  g_cmd.motion = MOTION_NONE;
  g_cmd.running = false;
  g_cmd.direction = DIR_NONE;
  setParamDefaults();
  g_cmd.resetSeq = g_cmd.resetSeq + 1;
}

void cmdSetRunning(bool on) {
  g_cmd.running = on;
}

void cmdSetMotion(uint8_t m) {
  if (m > MOTION_NONE) return;
  g_cmd.motion = m;
  if (m == MOTION_CONCERTINA || m == MOTION_INCHWORM) {
    g_cmd.direction = DIR_FORWARD;
  }
}

void cmdSetDirection(uint8_t d) {
  if (d == DIR_FORWARD || d == DIR_BACKWARD) {
    g_cmd.direction = d;
  }
}

// 范围检查写成 (v >= lo && v <= hi)，NaN 会被拒绝
bool cmdSetAmp(float v) {
  if (v >= AMP_MIN && v <= AMP_MAX) {
    g_cmd.amp = v;
    return true;
  }
  return false;
}

bool cmdSetWavelength(float v) {
  if (v >= WL_MIN && v <= WL_MAX) {
    g_cmd.wl = v;
    return true;
  }
  return false;
}

bool cmdSetFrequency(float v) {
  if (v >= FREQ_MIN && v <= FREQ_MAX) {
    g_cmd.freq = v;
    return true;
  }
  return false;
}

bool cmdSetSpeed(float v) {
  if (v >= SPEED_MIN && v <= SPEED_MAX) {
    g_cmd.speed = v;
    return true;
  }
  return false;
}

bool cmdSetOffset(float v) {
  if (v >= OFFSET_MIN && v <= OFFSET_MAX) {
    g_cmd.offset = v;
    return true;
  }
  return false;
}

void cmdRelax() {
#if OE_PIN >= 0
  // GPIO 写寄存器是原子的，在异步上下文里也可以直接做：输出立刻停掉
  digitalWrite(OE_PIN, HIGH);
#endif
  g_cmd.running = false;
  g_cmd.relaxSeq = g_cmd.relaxSeq + 1;
}

void cmdHold() {
  g_cmd.holdSeq = g_cmd.holdSeq + 1;
}
