// =====================================================================
// config.h —— snake_pwm 固件的全部可调参数
//
// 换通道、换进电方案、调速度/加速度限制、改 Wi-Fi 选项，都只改这个文件。
// 标定值（中位、方向、每度微秒数、软限位、PCA 振荡器频率）的默认值也在这里；
// 用串口命令改过并 save 之后，开机以 EEPROM 里的值为准
// （串口 'defaults' 再 'save' 可恢复成这里的值）。
// =====================================================================
#pragma once
#include <Arduino.h>

#define FW_NAME    "snake_pwm"
#define FW_VERSION "1.0.0"

// ---------------------------------------------------------------------
// 1. 舵机数量与 PCA9685 通道分配
// ---------------------------------------------------------------------
constexpr uint8_t N_SERVOS     = 12;    // 关节数（原版动作表按 12 节写死）
constexpr uint8_t PCA_CHANNELS = 16;
constexpr uint8_t PCA_I2C_ADDR = 0x40;  // 地址焊盘 A0..A5 都不焊

// 舵机编号 i（0 = 紧挨头部 ... 11 = 尾部）插在 PCA 通道 SERVO_CH[i]。
// 原版是"舵机 i 插通道 i"；现在空出 3/7/11/15 给 UBEC 进电。
constexpr uint8_t SERVO_CH[N_SERVOS] = {0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14};

// 进电通道：UBEC 的进电插头插在这些通道的排针上（只用 V+ 和 GND 两针），给 V+ 母线供电。
// 这些通道开机时设成全关，之后永远不写，绝不能输出 PWM。
//   INJECT_POINTS 4（默认）：UBEC 两根输出线在板外各焊两根带插头的短线 -> 3, 7, 11, 15
//   INJECT_POINTS 2        ：UBEC 两个原装插头直接插 -> 3, 11；7 和 15 成为空闲通道
// 既不在 SERVO_CH 也不在 INJECT_CH 里的通道算空闲通道，同样开机全关、之后不写。
#define INJECT_POINTS 4

#if INJECT_POINTS == 4
constexpr uint8_t INJECT_CH[] = {3, 7, 11, 15};
#elif INJECT_POINTS == 2
constexpr uint8_t INJECT_CH[] = {3, 11};
#else
#error "INJECT_POINTS must be 4 or 2"
#endif
constexpr uint8_t N_INJECT = sizeof(INJECT_CH) / sizeof(INJECT_CH[0]);

// ---------------------------------------------------------------------
// 2. 引脚（NodeMCU V3）
// ---------------------------------------------------------------------
constexpr uint8_t  I2C_SDA_PIN  = 4;       // D2 -> PCA SDA
constexpr uint8_t  I2C_SCL_PIN  = 5;       // D1 -> PCA SCL
constexpr uint32_t I2C_CLOCK_HZ = 400000;  // 出现 I2C 错误时可降到 100000

// 振荡器校准输入脚：D5 = GPIO14。只在 'oscmeasure' 时用杜邦线接被测通道的信号脚。
constexpr uint8_t CAL_PIN = 14;

// PCA9685 的 OE 脚（低电平有效）。-1 = 不接（板上 OE 已下拉，输出常开）。
// 要用时接到一个空闲脚，建议 12（D6）。接了以后 relax 会立刻把 OE 拉高。
#define OE_PIN -1

// ---------------------------------------------------------------------
// 3. 舵机标定默认值（TBSK20：270°，5–8.4 V；脉宽范围还没实测）
//    关节角 deg 以"直"为 0，脉宽 = centre_us + dir * us_per_deg * deg
// ---------------------------------------------------------------------
constexpr float SERVO_PWM_HZ = 50.0f;

// 默认假设 500–2500 us 对应 270°：2000 / 270 = 7.407 us/度，中位 1500 us
constexpr float DEFAULT_US_PER_DEG = 2000.0f / 270.0f;
constexpr float DEFAULT_CENTRE_US[N_SERVOS] = {1500, 1500, 1500, 1500, 1500, 1500,
                                               1500, 1500, 1500, 1500, 1500, 1500};
constexpr int8_t DEFAULT_DIR[N_SERVOS] = {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};

// 软限位（相对中位的度数）。原版动作会走到 ±90°，超出部分被限位截住。
constexpr float DEFAULT_MIN_DEG = -85.0f;
constexpr float DEFAULT_MAX_DEG = 85.0f;

// 硬限：无论标定怎么改，输出脉宽都不超出这个范围
constexpr float PULSE_MIN_US = 500.0f;
constexpr float PULSE_MAX_US = 2500.0f;

// 串口改标定时允许的范围
constexpr float USDEG_MIN     = 2.0f;
constexpr float USDEG_MAX     = 20.0f;
constexpr float LIMIT_ABS_MAX = 135.0f;   // 270° 舵机单边最多 135°

// PCA9685 内部振荡器频率。数据手册标称 25 MHz，实际各板差几个百分点，
// 用 'oscmeasure' 实测后 'save' 存进 EEPROM。
constexpr uint32_t PCA_OSC_HZ     = 25000000UL;
constexpr uint32_t PCA_OSC_MIN_HZ = 20000000UL;
constexpr uint32_t PCA_OSC_MAX_HZ = 33000000UL;

// 'oscmeasure'：输出的已知脉宽，以及要采的 PWM 周期数（50 个约 1 s）
constexpr float   OSC_MEASURE_PULSE_US = 1500.0f;
constexpr uint8_t OSC_MEASURE_PERIODS  = 50;

// 各舵机脉冲起点错开的计数（4096 = 一个 20 ms 周期；200 约 1 ms）。
// 让 12 路脉冲不在同一时刻开始，减小同步电流尖峰。0 = 不错开（同原版）。
constexpr uint16_t PULSE_PHASE_STEP = 200;

// ---------------------------------------------------------------------
// 4. 控制节拍、限速、渐变
// ---------------------------------------------------------------------
constexpr uint16_t TICK_HZ = 50;           // 控制节拍：每拍算一次目标并写 12 路舵机

constexpr float MAX_DEG_PER_S  = 250.0f;   // 每个舵机的最大角速度
constexpr float MAX_DEG_PER_S2 = 2000.0f;  // 每个舵机的最大角加速度
constexpr float POSE_DEG_PER_S = 60.0f;    // 复位/回直/'test'/回起始姿态时用的较低速度

constexpr float RAMP_S         = 1.5f;     // 蜿蜒启动时振幅 0 -> 满、Stop 时波的速度 1 -> 0（UNDULATION_STOP_FREEZE = false 时是振幅 满 -> 0）的渐变时间
constexpr float REVERSE_RAMP_S = 0.6f;     // 蜿蜒换向：先降到 0，换向，再升回来（各用这么久）

// 蜿蜒周期 = PERIOD_AT_FREQ1_S / freq。
// 原版每步把相位推进 1°（delay(10) + 12 次 100 kHz I2C 写，约 17 ms 一步），
// freq = 1 时一个周期约 360 × 17 ms ≈ 6 s。
constexpr float PERIOD_AT_FREQ1_S = 6.0f;

// 蜿蜒自动降频：保证 A·ω ≤ 这个比例 × MAX_DEG_PER_S，且 A·ω² ≤ 这个比例 × MAX_DEG_PER_S2。
// 波形形状不变，只是变慢；剩下的余量留给振幅/偏置/波长/启停包络的渐变。
constexpr float WAVE_LIMIT_FRACTION = 0.9f;
// 蜿蜒的波加上所有渐变，合起来给关节的速度/加速度不超过这个比例 × 限速。
// 剩下 2% 留给离散计算的误差，所以蜿蜒时限速器不用削波形。
constexpr float TOTAL_LIMIT_FRACTION = 0.98f;

// 蜿蜒行进方向的总符号。公式与原版相同：forward 用 +1。
// 装好后如果 App 的 Forward 实际让蛇往后走，把这里改成 -1。
constexpr int8_t UNDULATION_DIR_SIGN = 1;

// Stop（/mode 0）时蜿蜒怎么停：
//   true （默认）：波在 RAMP_S 内慢下来，停在当时的姿态；Start 后波从这个姿态再快起来（同伸缩、尺蠖）
//   false：振幅在 RAMP_S 内降到 0，停在"偏置直线"上；Start 后振幅从 0 升起
constexpr bool UNDULATION_STOP_FREEZE = true;

// 参数变化的渐变（不跳变）。速度和加速度都有上限，所以关节速度也是连续的。
// 偏置、波长只用剩下的速度余量（偏置优先），余量不够时自动变慢。
constexpr float AMP_SLEW_DEG_PER_S    = 20.0f;    // 振幅：最大变化速度
constexpr float AMP_ACC_DEG_PER_S2    = 40.0f;    //       加速度
constexpr float OFFSET_SLEW_DEG_PER_S = 20.0f;    // 偏置（摇杆转向）
constexpr float OFFSET_ACC_DEG_PER_S2 = 100.0f;
constexpr float FREQ_SLEW_PER_S       = 1.0f;     // freq 每秒最多变 1
constexpr float WL_SLEW_PER_S         = 0.25f;    // 波长每秒最多变 0.25
constexpr float WL_ACC_PER_S2         = 0.5f;
// 波长变化让尾部关节额外转动（相位速度多出 2π·dwl/dt），要占速度和加速度余量。
// 频率顶到自动降频的上限时，余量只剩约 10%，波长几乎变不动。所以波长正在变时，
// 波只用上限的这个比例（周期暂时拉长约 1/0.85 倍），波长到位后频率再升回来。
// 没顶到上限时不受影响。
constexpr float WL_CHANGE_WAVE_SHARE  = 0.85f;

// 伸缩/尺蠖关键帧：按原版的每度时间（5、10、30 ms/度）和停顿（100 ms、1000/speed ms）走。
// 每段的起止加减速做成梯形速度，峰值速度/加速度不超过下面这个比例 × 限速；
// 原版 5 ms/度、90° 的段在 225°/s、1800°/s² 下做不到，会自动拉长到约 0.5 s（原版 0.45 s）。
// 段开头原版的跳变由限速器接住，跑伸缩/尺蠖时限速器的速度上限也是这个比例 × MAX_DEG_PER_S（225°/s）。
constexpr float KF_LIMIT_FRACTION = 0.9f;
// 原版每写一个舵机约 0.6 ms（100 kHz I2C），所以原版实际每度比 delay 值慢。
// 0 = 只按 delay 值（5、10、30 ms/度）；0.6 = 接近原版实测速度。
constexpr float KF_WRITE_MS = 0.0f;
// Stop 时伸缩/尺蠖的时钟在这么长时间内慢到 0：舵机平稳减速后停在当时的姿态（不是瞬间冻结）
constexpr float KF_STOP_RAMP_S = 0.2f;

// 开始一个动作前先以 POSE_DEG_PER_S 回到起始姿态，误差小于这个值才开始
constexpr float    SETTLE_TOL_DEG    = 2.0f;
constexpr uint16_t SETTLE_TIMEOUT_MS = 4000;

// ---------------------------------------------------------------------
// 5. 上电顺序
// ---------------------------------------------------------------------
// 开机时 16 路全关（舵机无力、不耗电），等 STARTUP_DELAY_MS 后
// 每隔 STARTUP_STAGGER_MS 使能一个舵机（在中位）。舵机使能瞬间会全速转到中位、
// 电流接近堵转，所以一个一个来。'relax' 之后 'hold' 也按同样的顺序。
// 使能只走这一条路（'test' 不使能舵机）；依次使能进行中再发 'hold' 不重新开始，
// 任何两次使能之间至少隔 STARTUP_STAGGER_MS。
// 不接 V+ 检测时固件不知道舵机电源（UBEC）有没有电。NodeMCU 的 VIN 接侧排针 V+ 时两者同时来电，没有问题；
// 拔掉 VIN–V+ 线、只插 USB、UBEC 后通电时 12 个舵机会同时起动（见 README 3.3），或者接上下面的 V+ 检测。
constexpr uint16_t STARTUP_STAGGER_MS = 400;
constexpr uint16_t STARTUP_DELAY_MS   = 1000;
constexpr bool     BOOT_AUTO_HOLD     = true;    // false = 开机保持全关，等 'hold'

// V+ 检测（可选，要加一个电阻）：PCA 侧排针的 V+ 经 390 kΩ 电阻接 NodeMCU 的 A0。
// NodeMCU 板上 A0 本来有 220k/100k 分压（量 0–3.2 V），再串 390k 后满量程约 7.1 V，
// 6 V 时 ESP8266 的 ADC 脚约 0.85 V，舵机的电压尖峰也不会超出 ADC 的 1.0 V 量程。
//   0（默认）= 不检测。
//   1 = 检测：V+ 没电时舵机保持全关，开机等到 V+ 有电才依次使能；
//       运行中 V+ 掉电就立刻全关，来电后再依次使能（60 s 内掉电超过 VPLUS_MAX_RESUMES 次就不再自动使能，等 'hold'）。
// 打开检测却没接电阻时，A0 读到 0 V，舵机永远不使能（status 里能看到 V+ 电压）。
#define VPLUS_SENSE 0
constexpr float    VPLUS_FULL_SCALE_V = 7.1f;   // A0 读到 1023 时对应的 V+ 电压（串 390k 时约 7.1 V；用万用表核对后可微调）
// 有电门限要高过 USB 倒送：VIN 接着 V+、电池没接、只插 USB 时，USB 经 NodeMCU 板上的二极管
// 倒送到 V+ 约 4.5–4.9 V，这不算舵机电源。
// 掉电门限低于它：VIN 接着 V+ 又插着 USB 时，运行中拔掉电池 V+ 仍有约 4.5–4.9 V，不会被当成掉电
// （舵机改从 USB 取电），所以插着 USB 时仍要先拔 USB 再拔电池（见 README 3.4）。
constexpr float    VPLUS_ON_V         = 5.5f;   // 高于这个电压并持续 VPLUS_ON_MS 才算有电
constexpr float    VPLUS_OFF_V        = 4.0f;   // 连续两次（100 ms）低于这个电压算掉电
constexpr uint16_t VPLUS_ON_MS        = 500;
constexpr uint8_t  VPLUS_MAX_RESUMES  = 3;

// 防重启循环：连续 BOOT_LOOP_LIMIT 次启动都没能稳定运行 BOOT_STABLE_MS，
// 下一次启动就不自动使能舵机（多半是供电撑不住），等串口/HTTP 发 'hold'。
// 计数放在 RTC 内存里：按 RST 键或掉电不久的重启会累计，彻底断电后清零。
// 电压跌得很深（3.3 V 也掉下去）时 RTC 内存也可能被清掉，这时计数从 1 重来，防重启循环不起作用
// （不会误锁，只是失效；还没在实物上验证）。
constexpr uint8_t  BOOT_LOOP_LIMIT = 3;
constexpr uint32_t BOOT_STABLE_MS  = 30000;
constexpr uint32_t RTC_BOOT_SLOT   = 32;         // RTC 用户内存里的位置（4 字节一格；0..31 格是 OTA/eboot 用的）

// ---------------------------------------------------------------------
// 6. 步态参数默认值与有效范围（与原版相同；speed 原版不检查，这里限制成 0.1..100）
// ---------------------------------------------------------------------
constexpr float DEFAULT_AMP        = 40.0f;
constexpr float DEFAULT_FREQ       = 1.0f;
constexpr float DEFAULT_OFFSET     = 0.0f;
constexpr float DEFAULT_WL         = 1.0f;
constexpr float DEFAULT_SPEED_INCH = 1.0f;

constexpr float AMP_MIN    = 20.0f,  AMP_MAX    = 70.0f;
constexpr float WL_MIN     = 0.0f,   WL_MAX     = 3.0f;
constexpr float FREQ_MIN   = 0.5f,   FREQ_MAX   = 12.0f;
constexpr float OFFSET_MIN = -10.0f, OFFSET_MAX = 10.0f;
constexpr float SPEED_MIN  = 0.1f,   SPEED_MAX  = 100.0f;

// 蜿蜒实际用的最小波长。命令仍接受 WL_MIN..WL_MAX（0–3，回复和原版一样），
// 但小于这个值时动作按这个值走（/status 的 wl_eff）。收到小于它的新值时串口打印一行（连着再发同一个值不重复打印）。
// 原因：波长接近 0 时 12 个关节同相摆动，整条蛇像 C 字一样甩，摩擦力矩大很多。
// 电源仿真（sim_power.json，推荐接法 T3s，高摩擦地面，振幅 20、波长 0.1、周期 0.662 s）：
// UBEC 输出平均 10.6 A（舵机典型参数）、15 A（舵机参数偏大），超过 UBEC 的 10 A 连续电流；
// 舵机参数偏大时 V+ 跌到约 3.7 V。同样条件下波长 1 是 2.1 A / 5.9 A，V+ 不低于约 5.6 V。
// App 的滑块只发 1.0–3.0，不受影响。
constexpr float WL_GAIT_MIN = 1.0f;

// ---------------------------------------------------------------------
// 7. Wi-Fi（SSID/密码在 secrets.h）
// ---------------------------------------------------------------------
// 固定 IP：App.tsx 里写死了 http://192.168.236.121/。路由器网段正好是
// 192.168.236.x 时，把 USE_STATIC_IP 改成 1 就不用改 App；否则改 App 里的 IP，
// 或者在路由器上给 NodeMCU 做 DHCP 保留。
#define USE_STATIC_IP 0
constexpr uint8_t STATIC_IP[4]   = {192, 168, 236, 121};
constexpr uint8_t STATIC_GW[4]   = {192, 168, 236, 1};
constexpr uint8_t STATIC_MASK[4] = {255, 255, 255, 0};
constexpr uint8_t STATIC_DNS[4]  = {192, 168, 236, 1};

#define WIFI_HOSTNAME "snake"
#define AP_SSID       "snake-setup"            // 备用热点名，地址 192.168.4.1
constexpr uint16_t HTTP_PORT = 80;

// 连不上路由器这么久就开备用热点（开不起来时也按这个间隔重试）。这时动作在跑就先停下（App 发不了 Stop），
// 舵机停稳后再开热点，见 net.cpp 的 stopGaitWithoutLink()
constexpr uint32_t WIFI_AP_FALLBACK_MS = 20000;
constexpr uint32_t WIFI_AP_RETRY_MS    = 60000;  // 热点开着时重试路由器的间隔
constexpr uint8_t  WIFI_AP_MAX_DEFER   = 4;      // 有人连着热点时最多推迟几次（4 次 = 约 5 min 试一次）
constexpr uint32_t WIFI_AP_ATTEMPT_MS  = 15000;  // 热点开着时每次尝试连路由器的时长
// 连上路由器稳定这么久后关掉热点（动作在跑时推迟到舵机停稳；一直在跑时热点一直开着）
constexpr uint32_t WIFI_AP_STOP_MS     = 30000;

// ---------------------------------------------------------------------
// 8. 其他
// ---------------------------------------------------------------------
constexpr uint32_t SERIAL_BAUD  = 115200;
constexpr uint16_t LOG_BUF_SIZE = 4096;   // 串口输出环形缓冲（不阻塞控制节拍）
constexpr bool     LOG_HTTP     = true;   // 串口打印收到的 HTTP 命令
constexpr uint32_t PCA_CHECK_MS = 1000;   // 每秒读一次 PCA9685 的 MODE1/PRESCALE，发现掉电复位

// =====================================================================
// 编译期检查（不用改）
// =====================================================================
namespace cfgcheck {
constexpr bool allBelow(const uint8_t* a, size_t n, uint8_t limit) {
  for (size_t i = 0; i < n; ++i) {
    if (a[i] >= limit) return false;
  }
  return true;
}
constexpr bool contains(const uint8_t* a, size_t n, uint8_t v) {
  for (size_t i = 0; i < n; ++i) {
    if (a[i] == v) return true;
  }
  return false;
}
constexpr bool noDuplicates(const uint8_t* a, size_t n) {
  for (size_t i = 0; i < n; ++i) {
    for (size_t j = i + 1; j < n; ++j) {
      if (a[i] == a[j]) return false;
    }
  }
  return true;
}
constexpr bool disjoint(const uint8_t* a, size_t na, const uint8_t* b, size_t nb) {
  for (size_t i = 0; i < na; ++i) {
    if (contains(b, nb, a[i])) return false;
  }
  return true;
}
}  // namespace cfgcheck

static_assert(N_SERVOS == 12, "the original concertina/inchworm tables are written for 12 joints");
static_assert(sizeof(SERVO_CH) == N_SERVOS, "SERVO_CH must have exactly N_SERVOS entries");
static_assert(cfgcheck::allBelow(SERVO_CH, N_SERVOS, PCA_CHANNELS), "SERVO_CH: channel number >= 16");
static_assert(cfgcheck::allBelow(INJECT_CH, N_INJECT, PCA_CHANNELS), "INJECT_CH: channel number >= 16");
static_assert(cfgcheck::noDuplicates(SERVO_CH, N_SERVOS), "SERVO_CH: duplicate channel");
static_assert(cfgcheck::noDuplicates(INJECT_CH, N_INJECT), "INJECT_CH: duplicate channel");
static_assert(cfgcheck::disjoint(SERVO_CH, N_SERVOS, INJECT_CH, N_INJECT),
              "SERVO_CH contains a power-injection channel");
static_assert(DEFAULT_MIN_DEG <= 0.0f && DEFAULT_MAX_DEG >= 0.0f, "soft limits must include 0 (straight)");
static_assert(TICK_HZ >= 20 && TICK_HZ <= 200, "TICK_HZ out of range");
static_assert(MAX_DEG_PER_S > 0.0f && MAX_DEG_PER_S2 > 0.0f, "rate limits must be positive");
static_assert(POSE_DEG_PER_S > 0.0f && POSE_DEG_PER_S <= MAX_DEG_PER_S, "POSE_DEG_PER_S must be in (0, MAX_DEG_PER_S]");
static_assert(WAVE_LIMIT_FRACTION > 0.0f && WAVE_LIMIT_FRACTION < TOTAL_LIMIT_FRACTION && TOTAL_LIMIT_FRACTION <= 1.0f,
              "need 0 < WAVE_LIMIT_FRACTION < TOTAL_LIMIT_FRACTION <= 1");
static_assert(AMP_SLEW_DEG_PER_S > 0.0f && AMP_ACC_DEG_PER_S2 > 0.0f && OFFSET_SLEW_DEG_PER_S > 0.0f &&
                  OFFSET_ACC_DEG_PER_S2 > 0.0f && FREQ_SLEW_PER_S > 0.0f && WL_SLEW_PER_S > 0.0f && WL_ACC_PER_S2 > 0.0f,
              "slew rates and accelerations must be positive");
static_assert(WL_CHANGE_WAVE_SHARE > 0.0f && WL_CHANGE_WAVE_SHARE <= 1.0f, "WL_CHANGE_WAVE_SHARE must be in (0, 1]");
static_assert(WL_GAIT_MIN >= WL_MIN && WL_GAIT_MIN <= WL_MAX && DEFAULT_WL >= WL_GAIT_MIN,
              "need WL_MIN <= WL_GAIT_MIN <= DEFAULT_WL, WL_GAIT_MIN <= WL_MAX");
static_assert(VPLUS_SENSE == 0 || VPLUS_SENSE == 1, "VPLUS_SENSE must be 0 or 1");
static_assert(VPLUS_OFF_V > 0.0f && VPLUS_OFF_V < VPLUS_ON_V && VPLUS_ON_V < VPLUS_FULL_SCALE_V,
              "need 0 < VPLUS_OFF_V < VPLUS_ON_V < VPLUS_FULL_SCALE_V");
static_assert(KF_LIMIT_FRACTION > 0.0f && KF_LIMIT_FRACTION <= 1.0f, "KF_LIMIT_FRACTION must be in (0, 1]");
static_assert(UNDULATION_DIR_SIGN == 1 || UNDULATION_DIR_SIGN == -1, "UNDULATION_DIR_SIGN must be +1 or -1");
static_assert(RAMP_S > 0.0f && REVERSE_RAMP_S > 0.0f && PERIOD_AT_FREQ1_S > 0.0f && KF_STOP_RAMP_S > 0.0f,
              "times must be positive");
static_assert(PULSE_PHASE_STEP < 4096, "PULSE_PHASE_STEP must be < 4096");
static_assert(LOG_BUF_SIZE >= 256, "LOG_BUF_SIZE too small");
static_assert(RTC_BOOT_SLOT >= 32 && RTC_BOOT_SLOT + 3 <= 128,
              "RTC_BOOT_SLOT must be 32..125 (RTC user blocks 0..31 hold the OTA/eboot command)");
