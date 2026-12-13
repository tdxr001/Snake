"""蛇形机器人供电仿真：12 个 PWM 舵机全部插在头部的 PCA9685 上（星形接线），比较几种供电接法。

模型
  舵机负载：用 sim_wheel_size 的准静态摩擦模型，算每个关节每一时刻要出的力矩和转速；
    再用直流电机模型换算成舵机从电源取的电流。舵机里面是 H 桥 PWM，
    从电源取的功率 = 电机电压 × 电机电流（再加控制电路的静态电流），所以端电压低了电流反而变大。
  上电冲击：舵机第一次收到脉宽，会用满电压转到目标位置。起步电流 = 堵转电流，
    按电机机械时间常数衰减；到位前切成动态刹车（不从电源取电）。
  电路：直流电阻网络，节点电压法 + 牛顿迭代。
    元件：UBEC（输出电阻 + 限流 + 输入不够时的"压差"）、导线、插针接触电阻、PCA9685 板上 V+/GND 铜皮、
    端子台后面的反接保护 MOS 管、每个舵机的延长线 + 对插接头 + 自带线、NodeMCU 取电线。
  电池：开路电压 + 内阻 + 电池到 UBEC 的线和 XT30。UBEC 输出 6.0 V 时从电池取的功率 = 输出功率 / 效率；
    电池电压掉得太多时 UBEC 进入压差状态（占空比到顶），输出 = dmax·V电池 − I·(dmax²·R输入 + R压差)。
  场景：爬行（不同周期、地面）、上电（12 个同时 / 依次）、步态突然开始、k 个舵机堵转。
参数和出处在 PARAMS 里（"估计"的是没查到实测值的）。结果看量级和方案之间的比较。

用法：python tools/sim_power.py data/sim_power.json 图片输出路径.png
"""
import copy
import functools
import itertools
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_wheel_size as W  # noqa: E402

GRAV = 9.81
KGCM = 0.0980665                     # 1 kg·cm = 0.0980665 N·m
AWG = {18: 0.0210, 20: 0.0333, 22: 0.0530, 24: 0.0842, 26: 0.1339, 28: 0.2128}   # Ω/m，20 °C 实心铜

# ------------------------------------------------------------------ 参数
PARAMS = {
    "robot": {
        # 按 STL 逐层切片（4 层壁、30% 填充）+ 舵机 62.5 g×12 + 电子、电池、线、螺丝 = 2.04 kg（范围 1.87–2.19），
        # 当时电池按 26 g（2S 350 mAh）；换成下面 53 g 的 850 mAh：+27 g（加大电池管多的 PLA 不到 0.2 g，不算）
        "mass_kg": 2.04 + (53 - 26) / 1000.0,
        "n_axle": 14,                # 与 sim_wheel_size 一致
    },
    "gait": {"amp_deg": 40.0, "wl": 1.0},   # 原版默认 DEFAULT_AMP 40、DEFAULT_WL 1
    "firmware": {"max_deg_per_s": 250.0, "max_deg_per_s2": 2000.0, "kf_limit_fraction": 0.9,
                 # 步态参数的极端组合（高摩擦地面、各自最快周期）。App 的滑条：振幅 20–70、波长 1–3；
                 # 振幅 20 时周期最短。波长 < 1 只能从串口/HTTP 设（固件范围 0–3）：波长趋近 0 时 12 个关节
                 # 同相、整条蛇像 C 字一样甩，摩擦力矩大很多（波长正好 0 时摩擦模型不收敛，用 0.1 代替）
                 "extreme_gaits": [[20, 1.0], [20, 3.0], [40, 3.0], [70, 1.0], [70, 3.0], [20, 0.1], [40, 0.1]]},   # 伸缩/尺蠖关键帧巡航最高 0.9 × 限速   # 新固件限速；蜿蜒步态最快周期 = 2π·A / (0.9·限速)
    "surfaces": {
        "O型圈轮 平地": {"mu_t": 0.8, "delta": 0.15, "lift": 0.55, "od": 10.41, "belly": None},
        "高摩擦 + 10% 肚皮拖地": {"mu_t": 1.0, "delta": 0.25, "lift": 0.55, "od": 10.41, "belly": 0.10},
    },
    # TBSK20：标签 5–8.4 V，没有公开的电气参数。用同级 20 kg·cm 数字舵机的规格书，折算到 6 V：
    #   典型：DS3218 2.02 A、DS3225 2.12 A、FT5320M 2.3 A → 堵转 2.3 A，0.16 s/60°，空载 0.12 A（FeeTech/Hiwonder）
    #   偏大：FT5325M 3.0 A ×1.1 余量 = 3.3 A，0.14 s/60°，空载 0.25 A
    #   机械时间常数 28 ms：ServoProject 对 DS3225 的辨识（借用值）
    "servo": {
        "typ":  {"v_ref": 6.0, "tau_stall_kgcm": 20.0, "i_stall": 2.3, "i_noload": 0.12,
                 "s_per_60": 0.16, "i_idle": 0.006, "tau_m": 0.028, "supply": "buck"},
        "high": {"v_ref": 6.0, "tau_stall_kgcm": 20.5, "i_stall": 3.3, "i_noload": 0.25,
                 "s_per_60": 0.14, "i_idle": 0.010, "tau_m": 0.020, "supply": "pulse"},
    },
    "servo_lead": {"len_m": 0.29, "awg": 24},          # 用户：13 寸 iPad 长边 + 1 cm ≈ 29 cm；线径未知，按 24AWG
    "contact_ohm": {"typ": 0.015, "high": 0.030},     # 2.54 mm 杜邦/JR 母端子插在方针上，每个触点
                                                      #（JST RCY 新件 ≤10 mΩ、Harwin M20 新件 ≤20 / 老化后 ≤30 mΩ）
    "pin_rating_a": 3.0,                              # 2.54 mm 插针/压接端子常见额定（M20、C-Grid、Mini-PV 都是 3 A，温升 30 K）
    # PCA9685 板上铜皮：data/pca9685_clone_network.json（按 Adafruit 板文件算的电阻网络；克隆板没焊 MOS 管）
    "terminal_ohm": 0.003,                            # 绿色端子每个触点
    "gnd_sliver_rating_a": 1.5,                       # 两块 GND 铺铜之间的板边细条（0.3–0.5 mm），每条长期约 1–2 A（IPC 估算）
    # Hobbywing UBEC 10A(2-6S) 30603000：说明书 6.0 V = 拨码 关/关/开，持续 10 A、峰值 20 A，输入 6–25.2 V，
    #   输入不防反接，两根输出线各一个 JR 插头（只有 +/−）。下面没公开的都是估计：
    #   输出电阻 15 mΩ（稳压精度按 10 A 掉 2.5% 估）；过流按同系列 HV 款"超过 25 A 断电再重启"（打嗝）；
    #   压差：10 A 时要 6.8 V 输入才能稳住 6.0 V → dmax 0.95、r_do 45 mΩ；输出线 20AWG、18 cm（看照片估）
    "ubec": {"v_set": 6.0, "r_out": 0.015, "i_cont": 10.0, "i_peak": 20.0, "eff": 0.90,
             "dmax": 0.95, "r_do_ohm": 0.045,
             "lead_awg": 20, "lead_len_m": 0.18},
    "battery": {
        "cells": 2,
        "voc": {"满电": 8.4, "中": 7.6, "该充电": 7.3, "过放": 7.0},   # 静置电压（每节 4.2 / 3.8 / 3.65 / 3.5 V）
        "corner_state": {"typ": "中", "high": "该充电"},
        # 推荐电池：2S 850 mAh 扁电池（例 GNB 850 80C，62×30×15 mm，53 g），放加大的电池管（README 3.7）
        "capacity_mah": 850, "mass_g": 53, "usable_fraction": 0.8,
        # 整包内阻（充电器测的直流内阻，每节 × 2）：小电池每节读数偏高——2S 450 新的约 20–23、轻度用过 30–40 mΩ/节；
        #   550 mAh 电芯磨合后 15–20；1000 mAh 电芯 10–20；1300 mAh 5–10；1500 mAh 级 <10 很好、15–20 偏旧、>20 该换
        #   （intofpv.com 论坛实测、oscarliang.com、brushlesswhoop.com）。850 mAh 取典型 15、偏大（旧电池）30 mΩ/节
        "r_int_ohm": {"typ": 0.030, "high": 0.060},
        "lead_awg": 20, "lead_len_m": 0.20,           # 电池线 + UBEC 输入线，单程；电池节放头后第一节时约 0.12–0.20 m
        "contact_ohm": 0.0012,                        # XT30 每个触点
        "lead_od_mm": 1.8,                            # 20AWG 硅胶线外径；正负两根分走两个孔，只过头节
    },
    # 换不同大小的电池对比（推荐接法）。尺寸、重量是厂家或店家页面上的；内阻按上面的实测范围取，容量越大每节越小。
    # 原电池管内腔 31 × 12，只放得下第一个；其余要加大的电池管（33 × 20）
    "battery_options": [
        {"name": "2S 350 mAh（55×30×7.5，原电池管）", "capacity_mah": 350, "mass_g": 26, "size_mm": [55, 30, 7.5],
         "r_int_ohm": {"typ": 0.060, "high": 0.130}, "bay": "原电池管"},
        {"name": "2S 650 mAh（Tattu 75C，57×31×12）", "capacity_mah": 650, "mass_g": 43, "size_mm": [57, 31, 12],
         "r_int_ohm": {"typ": 0.040, "high": 0.080}, "bay": "加大电池管"},
        {"name": "2S 850 mAh（GNB 80C，62×30×15）", "capacity_mah": 850, "mass_g": 53, "size_mm": [62, 30, 15],
         "r_int_ohm": {"typ": 0.030, "high": 0.060}, "bay": "加大电池管"},
        {"name": "2S 1450 mAh（GNB 2S2P HV 100C，71×30×18）", "capacity_mah": 1450, "mass_g": 72, "size_mm": [71, 30, 18],
         "r_int_ohm": {"typ": 0.024, "high": 0.050}, "bay": "加大电池管"},
    ],
    "logic": {"i_avg": 0.08, "i_peak": 0.40, "vin_min": 4.6,     # NodeMCU 从 PCA 侧排针 V+ 取电：VIN → AMS1117（压差最坏 1.3 V）→ 3.3 V
              "jumper_awg": 26, "jumper_len_m": 0.20},
    "layout": {"head_offset_m": 0.176, "pitch_m": 0.085, "slack_per_joint_m": 0.010,   # 舵机 0 到 PCA 排针约 0.186 m
               "ext_std_m": [0.10, 0.15, 0.20, 0.30, 0.50, 0.60, 0.80, 1.00]},
    "ycable": {"awg": {"typ": 22, "high": 26}, "len_m": 0.15,    # Y 线常见 22AWG，便宜的有 26AWG；每段 15 cm
               "jumper_len_m": 0.15},                            # 两头都是插头的舵机线
    "harness": {"awg": 22, "len_m": 0.10, "solder_ohm": 0.0005},  # 板外焊的进电短线（剪下来的 22AWG 延长线）
    "m5_servo2": {"v_set": 5.0, "r_out": 0.015, "i_lim": 3.5, "seg_ohm": 0.0004, "dmax": 0.95, "r_do_ohm": 0.05,
                  "eff": 0.90},
    "lm2596": {"v_set": 5.5, "r_out": 0.030, "i_lim": 3.6, "dmax": 1.0, "r_do_ohm": 0.40, "eff": 0.80},
}


# ------------------------------------------------------------------ 电路求解
class Circuit:
    """两端元件网络：元件电流 I_ab = f(V_a - V_b)（从 a 经元件流到 b）。节点 'gnd' 是参考点。"""

    def __init__(self):
        self.idx = {"gnd": -1}
        self.res = []      # (a, b, R, tag)
        self.nl = []       # (a, b, f, tag)
        self.src = {}      # tag → 电源参数（算电池电压用）

    def n(self, name):
        if name not in self.idx:
            self.idx[name] = len(self.idx) - 1
        return self.idx[name]

    def R(self, a, b, ohm, tag=""):
        self.res.append((self.n(a), self.n(b), max(float(ohm), 1e-6), tag))

    def F(self, a, b, f, tag=""):
        self.nl.append((self.n(a), self.n(b), f, tag))

    def source(self, plus, minus, v, r, i_lim=None, tag="src"):
        """电压源 v、内阻 r、限流 i_lim（平滑），+ 端 plus。"""
        def f(vab, v=v, r=r, i_lim=i_lim):
            i_out = (v - vab) / r
            if i_lim is not None:
                k = 0.05
                x = (i_out - i_lim) / k
                i_out = i_out - k * (np.logaddexp(0.0, x))
            return -i_out
        self.F(plus, minus, f, tag)

    def dcdc(self, plus, minus, v_set, r_out, i_lim, voc, r_in, dmax, r_do, eff, tag="ubec"):
        """电池供电的降压模块：
        稳压时   V = v_set − I·r_out；
        压差时   V = dmax·voc − I·(dmax²·r_in + r_do)（占空比到顶，电池电流 ≈ dmax·I）；
        取两者电流的平滑最小值，再平滑限流 i_lim。"""
        k = 0.05
        r_d = dmax**2 * r_in + r_do

        def f(vab):
            i_reg = (v_set - vab) / r_out
            i_drop = (dmax * voc - vab) / r_d
            i_out = -k * np.logaddexp(-i_reg / k, -i_drop / k)
            if i_lim is not None:
                i_out = i_out - k * np.logaddexp(0.0, (i_out - i_lim) / k)
            return -i_out
        self.F(plus, minus, f, tag)
        self.src[tag] = dict(plus=plus, minus=minus, v_set=v_set, r_out=r_out, voc=voc, r_in=r_in,
                             dmax=dmax, r_d=r_d, eff=eff, regulated=v_set < 50)

    def input_side(self, tag):
        """解完以后：这个模块的输出电流、输入端电压、电池电流、是否在压差状态。"""
        s = self.src[tag]
        v = self.v(s["plus"]) - self.v(s["minus"])
        i = max(-[f for a, b, f, t in self.nl if t == tag][0](v), 0.0)
        i_reg = (s["v_set"] - v) / s["r_out"]
        i_drop = (s["dmax"] * s["voc"] - v) / s["r_d"]
        if i_drop < i_reg:                               # 压差
            i_in = s["dmax"] * i
            v_in = s["voc"] - i_in * s["r_in"]
            return i, v_in, i_in, s["regulated"]        # 电池直接接（没有稳压）不算压差
        p_in = v * i / s["eff"]
        disc = s["voc"] ** 2 - 4 * s["r_in"] * p_in
        v_in = (s["voc"] + np.sqrt(max(disc, 0.0))) / 2
        return i, v_in, p_in / v_in, False

    def guess(self, v0):
        """初值：正端节点（V*、*+）取 v0，负端取 0，避免牛顿法跑到负电压的假解。"""
        x = np.zeros(len(self.idx) - 1)
        for name, i in self.idx.items():
            if i >= 0 and (name.startswith("V") or name.endswith("+")):
                x[i] = v0
        return x

    def solve(self, x0=None, tol=1e-9, iters=200, v0=6.0):
        N = len(self.idx) - 1
        x = self.guess(v0) if x0 is None or len(x0) != N else x0.copy()

        def V(i):
            return 0.0 if i < 0 else x[i]
        for _ in range(iters):
            Fv = np.zeros(N)
            J = np.zeros((N, N))

            def stamp(a, b, I, g):
                if a >= 0:
                    Fv[a] += I
                    J[a, a] += g
                if b >= 0:
                    Fv[b] -= I
                    J[b, b] += g
                if a >= 0 and b >= 0:
                    J[a, b] -= g
                    J[b, a] -= g
            for a, b, R, _ in self.res:
                g = 1.0 / R
                stamp(a, b, (V(a) - V(b)) * g, g)
            for a, b, f, _ in self.nl:
                vab = V(a) - V(b)
                h = 1e-5
                I = f(vab)
                g = (f(vab + h) - f(vab - h)) / (2 * h)
                stamp(a, b, I, g)
            dx = np.linalg.solve(J + 1e-12 * np.eye(N), -Fv)
            s = min(1.0, 0.5 / max(1e-12, np.abs(dx).max()))
            x = x + s * dx
            if np.abs(dx).max() < tol:
                break
        self.x = x
        return x

    def v(self, name):
        i = self.idx[name]
        return 0.0 if i < 0 else self.x[i]

    def currents(self):
        """每个元件的电流（a→b）和标签。"""
        out = []
        for a, b, R, tag in self.res:
            va = 0.0 if a < 0 else self.x[a]
            vb = 0.0 if b < 0 else self.x[b]
            out.append((tag, (va - vb) / R, R))
        for a, b, f, tag in self.nl:
            va = 0.0 if a < 0 else self.x[a]
            vb = 0.0 if b < 0 else self.x[b]
            out.append((tag, f(va - vb), None))
        return out


# ------------------------------------------------------------------ 舵机模型
V_KNEE = 3.0      # 端电压低于这个值，舵机控制电路已经不正常；按电阻性负载处理，只为让方程好解


def p_to_current(p, v):
    """H 桥：从电源取电流 = 功率 / 端电压（恒功率）。低于 V_KNEE 改成过原点的直线。"""
    if v >= V_KNEE:
        return p / v
    return p / V_KNEE * max(v, 0.0) / V_KNEE


class Servo:
    def __init__(self, v_ref, tau_stall_kgcm, i_stall, i_noload, s_per_60, i_idle, tau_m, supply="buck", **_):
        self.R = v_ref / i_stall                                      # 电机 + H 桥 + 内部线，Ω
        self.kt = tau_stall_kgcm * KGCM / (i_stall - i_noload)        # 输出轴 N·m/A（含齿轮效率）
        self.w_nl = np.radians(60.0) / s_per_60                       # 空载转速 rad/s（v_ref 下）
        self.ke = (v_ref - i_noload * self.R) / self.w_nl             # V/(rad/s)
        self.i_fric = max(i_noload - i_idle, 0.0)
        self.i_idle, self.i_noload, self.tau_m = i_idle, i_noload, tau_m
        self.i_stall, self.v_ref = i_stall, v_ref
        self.supply = supply        # "buck"：H 桥斩波频率高，电源电流 = 电机功率 / 端电压
                                    # "pulse"：斩波频率低、电流断续，电源电流 ≈ 电机电流（偏保守）

    def steady_current(self, v, tau, w):
        """输出力矩 tau（N·m，与 w 同号 = 做正功）、转速 w（rad/s）、端电压 v → (电源电流, 是否跟不上)。"""
        s = np.tanh(w / 0.05)
        im = tau / self.kt + s * self.i_fric
        vm = im * self.R + self.ke * w
        sat = abs(vm) > v
        if sat:                                       # 占空比 100% 还不够：舵机掉速，摩擦力矩照样要出，
            im = np.sign(im) * min(abs(im), max(v, 0.0) / self.R)   # 电流按力矩要求算，最多到 v/R（堵转）
            return abs(im) + self.i_idle, True        # 满占空比：电源电流 = 电机电流
        if self.supply == "pulse":
            return abs(im) + self.i_idle, bool(sat)
        p = max(vm * im, 0.0)
        return p_to_current(p, v) + self.i_idle, bool(sat)


# ------------------------------------------------------------------ 关节力矩（来自 sim_wheel_size）
def friction_params(surface):
    R = surface["od"] / 2
    mu_f = 0.3 * 1.3 / R + surface["delta"] / R
    if surface["belly"] is None:
        clearance = W.BOTTOM - (W.AXLE_Z - R + surface["lift"])
        fb = W.belly_fraction(clearance, 0.4)
    else:
        fb = surface["belly"]
    return mu_f, surface["mu_t"], fb


def shape_loads(surface, phi_t, dphi_t, dt, record_from=0):
    """给定关节角 φ(t)（steps×12，rad）和角速度，按准静态摩擦模型算每个关节的舵机输出力矩
    （N·mm / 每根轴载荷 N，正 = 和关节转向同向时做正功）。摩擦是库仑型，力矩和快慢无关。"""
    mu_f, mu_t, fb = friction_params(surface)
    mu_b, eps = 0.3, 0.05
    B0, th0, g = np.zeros(2), 0.0, np.zeros(3)
    taus = []
    for s in range(len(phi_t)):
        phi, dphi = phi_t[s], dphi_t[s]
        P, H, link, J = W.contacts(B0, th0, phi)
        v_shape = np.zeros_like(P)
        for j in range(W.N_JOINT):
            m = link > j
            v_shape[m] += dphi[j] * W.perp(P[m] - J[j])
        g = W.solve_body_velocity(P - B0, v_shape, W.u(H), mu_f, mu_t, fb, mu_b, eps, g)
        if s >= record_from:
            tdir = W.u(H)
            ndir = W.perp(tdir)
            v = g[:2] + g[2] * W.perp(P - B0) + v_shape
            vt = (v * tdir).sum(1)
            vn = (v * ndir).sum(1)
            sp = np.sqrt(mu_f**2 * vt**2 + mu_t**2 * vn**2 + eps**2)
            Fw = -(1 - fb) * (mu_f**2 * vt[:, None] * tdir + mu_t**2 * vn[:, None] * ndir) / sp[:, None]
            Fw -= fb * mu_b * v / np.sqrt((v**2).sum(1) + eps**2)[:, None]
            tau = np.zeros(W.N_JOINT)
            for j in range(W.N_JOINT):
                m = link > j
                rr = P[m] - J[j]
                tau[j] = -(rr[:, 0] * Fw[m, 1] - rr[:, 1] * Fw[m, 0]).sum()   # 舵机给下游的力矩
            taus.append(tau)
        B0 = B0 + g[:2] * dt
        th0 = th0 + g[2] * dt
    return np.array(taus)


def gait_loads(surface, amp_deg, wl, steps=120):
    """蜿蜒步态一个周期（跑两个周期，记第二个）：力矩（N·mm/N）和 dφ/dt（rad / 周期）。"""
    A = np.radians(amp_deg)
    beta = wl * 2 * np.pi / (W.N_JOINT - 1)
    t = np.arange(2 * steps) / steps
    arg = 2 * np.pi * t[:, None] - np.arange(W.N_JOINT)[None, :] * beta
    phi = A * np.sin(arg)
    dphi = A * 2 * np.pi * np.cos(arg)
    taus = shape_loads(surface, phi, dphi, 1.0 / steps, record_from=steps)
    return taus, dphi[steps:]


def concertina_loads(surface, deg_per_s=143.0, dt=0.01):
    """原版 concertina 第一段：关节 5、9、10 往 +、6、7、11 往 −，同时从 0 转到 90°。
    原版每度 delay(5) + 6 次 I2C 写，约 7 ms/度 ≈ 143°/s。"""
    signs = np.zeros(W.N_JOINT)
    for j, sg in {5: 1, 6: -1, 7: -1, 9: 1, 10: 1, 11: -1}.items():
        signs[j] = sg
    w = np.radians(deg_per_s)
    n = int(np.ceil(np.radians(90) / w / dt))
    t = np.arange(n) * dt
    phi = signs[None, :] * np.minimum(w * t, np.radians(90))[:, None]
    dphi = signs[None, :] * np.where(w * t < np.radians(90), w, 0.0)[:, None]
    taus = shape_loads(surface, phi, dphi, dt)
    return taus, dphi


# ------------------------------------------------------------------ 接线
def cable_lengths(P):
    """每个舵机从 PCA9685 排针到舵机的走线长度、要配的延长线长度。舵机 j 在第 j 个关节（头后面 j 节）。"""
    L = P["layout"]
    lead = P["servo_lead"]["len_m"]
    out = []
    for j in range(W.N_JOINT):
        path = L["head_offset_m"] + L["pitch_m"] * j + L["slack_per_joint_m"] * (j + 1)
        need = path - lead + 0.03
        ext = 0.0
        if need > 0:
            ext = next((e for e in L["ext_std_m"] if e >= need), L["ext_std_m"][-1])
        out.append({"servo": j, "path_m": round(path, 3), "ext_m": ext})
    return out


BOARD_NET = os.path.join(HERE, "..", "data", "pca9685_clone_network.json")
V_SIDE = {"TERM_VP_IN", "FET_IN", "FET_OUT", "C2P_TOP", "C2P_BOT", "VIA_VP", "SIDE_A_VP", "SIDE_B_VP"}


def board_node(name):
    """板子网络的节点名 → 电路里的名字：第 n 路 V+ → Vn，GND → Gn；其余 V+ 节点加 V_，GND 节点加 G_。"""
    if name.startswith("CH"):
        n, kind = name[2:].split("_")
        return ("V" if kind == "VP" else "G") + n
    return ("V_" if name in V_SIDE else "G_") + name


def add_board(c, corner, genuine=False):
    """克隆板（或正品 Adafruit 板）的 V+/GND 铜皮网络。偏大参数时铜皮电阻 ×1.4（便宜板的铜可能不到 1 oz）。"""
    net = json.load(open(BOARD_NET, encoding="utf-8"))
    rep = net["正品_Adafruit_替换"]
    k_cu = 1.0 if corner == "typ" else 1.4
    for sg in net["segments"]:
        a, b, r = sg["a"], sg["b"], sg["r_ohm"] * k_cu
        pair = {a, b}
        tag = "rail_v" if (a in V_SIDE or a.endswith("_VP")) else "rail_g"
        if "edge sliver" in sg.get("note", ""):
            # GND 两块铺铜（端子/侧排针那块 ↔ 16 路排针那块）之间的板边细铜条。约化网络里一条物理细条
            # 拆成了好几条等效边：A 侧 = 接 SIDE_A_GND/C2N 的边，B 侧 = 接 SIDE_B_GND 的边。
            # 标签带方向：_f = a 端在端子那块（电流 a→b 为正就是流向 16 路那块）
            side = "B" if "SIDE_B_GND" in pair else "A"
            fwd = a in ("SIDE_A_GND", "SIDE_B_GND", "C2N")
            tag = f"sliver_{side}_{'f' if fwd else 'r'}"
        if pair == {"C2P_BOT", "VIA_VP"}:
            tag = "feed"                                # 端子来的 V+：1.778 mm 线 + 3 个过孔
        if pair == {"FET_IN", "FET_OUT"}:
            tag = "fet"
            if genuine:                                 # 正品板：IRLML6401，热了 Rds 变大
                r = rep["FET_IN-FET_OUT_ohm"] * (1.0 if corner == "typ" else 1.6)
        elif genuine and pair == {"TERM_VP_IN", "FET_IN"}:
            r = rep["TERM_VP_IN-FET_IN_ohm"] * k_cu
        elif genuine and pair == {"FET_OUT", "C2P_TOP"}:
            r = rep["FET_OUT-C2P_TOP_ohm"] * k_cu
        c.R(board_node(a), board_node(b), r, tag)


def logic_on_rail(topo, logic="rail"):
    """NodeMCU 是不是从舵机排取电（build() 接不接逻辑负载）。M5 Servo2 的逻辑电走 M-Bus，不在舵机排上。"""
    return logic == "rail" and topo != "m5"


def build(topo, P, servo_ch, inj_ch, corner, ext_awg=26, logic="rail", servo_lead_awg=None,
          battery_voc=None, battery_r=None):
    """搭电路。topo：
      terminal / terminal_fet：UBEC 接绿色端子（克隆板没有 MOS 管 / 正品 Adafruit 有 IRLML6401）
      inject：UBEC 的两个插头直接插在两个空通道的排针上
      inject_y：全用现成件分到 4 个空通道：UBEC 插头 → Y 线母座，Y 线公头 → 通道 a，Y 线另一母座 → 双头线 → 通道 b
      inject4：UBEC 输出线剪掉插头，板外各焊两根带插头的短线，插 4 个空通道
      solder_pins：UBEC 用 18AWG 线直接焊在第 3、12 路排针背面（参考）
      custom：自画板，2 oz 铜、宽铺铜，XT30 进电（参考）
      m5：M5Stack Servo2（两颗 5 V buck，各管 8 路）
      lm2596：原版的 LM2596 5.5 V 模块，按 inject 的接法
      direct2s：不用 UBEC，2S 电池直接接到 4 个空通道（7.0–8.4 V，没有稳压也没有限流）
    corner: 'typ' / 'high'（接触电阻、线阻、铜皮、MOS 管取偏大值）。"""
    c = Circuit()
    rc = P["contact_ohm"][corner]
    cheap = 1.0 if corner == "typ" else 1.3          # 便宜线材常常偏细 / 铜包铝
    real_board = topo in ("terminal", "terminal_fet", "inject", "inject_y", "inject4", "solder_pins", "lm2596",
                          "direct2s")
    if real_board:
        add_board(c, corner, genuine=(topo == "terminal_fet"))
        side_v, side_g = "V_SIDE_A_VP", "G_SIDE_A_GND"
    else:                                             # 理想化的 V+ / GND 排（自画板、M5）
        seg = {"custom": 0.0001, "m5": P["m5_servo2"]["seg_ohm"]}[topo]
        for k in range(15):
            if topo == "m5" and k == 7:               # Servo2：两组 8 路各自一路 5 V，V+ 不连在一起
                c.R("G7", "G8", seg, "rail_g")
                continue
            c.R(f"V{k}", f"V{k+1}", seg, "rail_v")
            c.R(f"G{k}", f"G{k+1}", seg, "rail_g")
        side_v, side_g = "V0", "G0"
    c.R("G0", "gnd", 1e-6, "ref")                     # 第 0 路 GND 作参考点

    ub = P["ubec"]
    lead_r = AWG[ub["lead_awg"]] * ub["lead_len_m"] * cheap
    bt = P["battery"]
    voc = bt["voc"][bt["corner_state"][corner]] if battery_voc is None else battery_voc
    r_batt = bt["r_int_ohm"][corner] if battery_r is None else battery_r
    r_in = r_batt + 2 * AWG[bt["lead_awg"]] * bt["lead_len_m"] * cheap + 2 * bt["contact_ohm"]
    if topo == "m5":
        m5 = P["m5_servo2"]
        for grp, node in ((0, 0), (1, 8)):             # 两颗 buck，各管 8 路，从电池直接取电（XT60）
            c.dcdc(f"M{grp}+", f"M{grp}-", m5["v_set"], m5["r_out"], m5["i_lim"], voc, r_in, m5["dmax"],
                   m5["r_do_ohm"], m5["eff"], f"buck{grp}")
            c.R(f"M{grp}+", f"V{node + 3}", 0.002, "m5_out")
            c.R(f"M{grp}-", f"G{node + 3}", 0.002, "m5_out")
    else:
        if topo == "direct2s":                         # 电池直接接：V = Voc − I·R输入，不限流
            src = {"v_set": 99.0, "r_out": 0.001, "i_lim": None, "dmax": 1.0, "r_do_ohm": 0.0, "eff": 1.0}
        else:
            src = P["lm2596"] if topo == "lm2596" else dict(ub, i_lim=ub["i_peak"])
        c.dcdc("U+", "U-", src["v_set"], src["r_out"], src["i_lim"], voc, r_in, src["dmax"], src["r_do_ohm"],
               src["eff"], "ubec")
        if topo in ("terminal", "terminal_fet"):
            # 两根输出线并联接到端子台（UBEC 的 JR 插头要剪掉，或者另做转接线）
            r_term = P["terminal_ohm"] * rc / P["contact_ohm"]["typ"]     # 偏大参数时和插针触点一样 ×2
            c.R("U+", "V_TERM_VP_IN", lead_r / 2 + r_term, "ubec_lead")
            c.R("U-", "G_TERM_GND", lead_r / 2 + r_term, "ubec_lead")
        elif topo == "solder_pins":
            r18 = AWG[18] * 0.15 * cheap + 0.0005
            for ch in (3, 12):                         # 两对 18AWG 线焊在排针背面
                c.R("U+", f"V{ch}", r18 * 2, "ubec_lead")
                c.R("U-", f"G{ch}", r18 * 2, "ubec_lead")
        elif topo == "custom":
            r_pcb = 0.15 * AWG[18] + 2 * bt["contact_ohm"]
            c.R("U+", "V7", r_pcb, "ubec_lead")
            c.R("U-", "G7", r_pcb, "ubec_lead")
        else:                                          # 从空通道的排针进电：UBEC（或电池转接线）有两根输出线
            n_plug = 2
            for p in range(n_plug):
                mine = inj_ch[p::n_plug]               # 这根输出线负责的通道
                c.R("U+", f"P{p}+", lead_r, "ubec_lead")
                c.R("U-", f"P{p}-", lead_r, "ubec_lead")
                if topo == "inject_y":
                    # 全用现成件：UBEC 插头插进 Y 线的一个母座（YA）；Y 线的公头插通道 a；
                    # Y 线另一个母座（YB）插一根"两头都是插头"的线，插到通道 b。
                    a, b = mine
                    ya = P["ycable"]
                    yr = AWG[ya["awg"][corner]] * ya["len_m"] * cheap           # Y 线每一段
                    dr = AWG[ya["awg"][corner]] * ya["jumper_len_m"] * cheap    # 两头插头的线
                    c.R(f"P{p}+", f"YA{p}+", rc, f"y_plug_v{p}")              # UBEC 插头 ↔ Y 线母座
                    c.R(f"P{p}-", f"YA{p}-", rc, f"y_plug_g{p}")
                    c.R(f"YA{p}+", f"J{p}+", yr, "y_wire")
                    c.R(f"YA{p}-", f"J{p}-", yr, "y_wire")
                    c.R(f"J{p}+", f"V{a}", yr + rc, f"inj_pin_v{a}")
                    c.R(f"J{p}-", f"G{a}", yr + rc, f"inj_pin_g{a}")
                    c.R(f"J{p}+", f"V{b}", yr + 2 * rc + dr, f"inj_pin_v{b}")
                    c.R(f"J{p}-", f"G{b}", yr + 2 * rc + dr, f"inj_pin_g{b}")
                elif topo in ("inject4", "direct2s", "lm2596"):
                    # 输出线剪掉插头，在板子外面各焊两根带插头的短线（剪下来的延长线插头那一头），各插一个通道
                    hn = P["harness"]
                    hr = AWG[hn["awg"]] * hn["len_m"] * cheap + hn["solder_ohm"]
                    for ch in mine:
                        c.R(f"P{p}+", f"V{ch}", hr + rc, f"inj_pin_v{ch}")
                        c.R(f"P{p}-", f"G{ch}", hr + rc, f"inj_pin_g{ch}")
                else:                                  # inject：UBEC 插头直接插在通道排针上（每根线一个通道）
                    assert len(mine) == 1, mine
                    ch = mine[0]
                    c.R(f"P{p}+", f"V{ch}", rc, f"inj_pin_v{ch}")
                    c.R(f"P{p}-", f"G{ch}", rc, f"inj_pin_g{ch}")
    # 舵机支路
    lens = cable_lengths(P)
    lead_awg = servo_lead_awg or P["servo_lead"]["awg"]
    for j, ch in enumerate(servo_ch):
        ext = lens[j]["ext_m"]
        r = rc + AWG[lead_awg] * P["servo_lead"]["len_m"] * cheap
        if ext > 0:
            r += rc + AWG[ext_awg] * ext * cheap
        c.R(f"V{ch}", f"S{j}+", r, f"servo{j}_v")
        c.R(f"S{j}-", f"G{ch}", r, f"servo{j}_g")
    # NodeMCU 取电：杜邦线接侧排针（已焊排针的那一端，挨着第 0 路）V+ → VIN、GND → G
    # （M5 Servo2 的逻辑电走 M-Bus，不接在舵机排上）
    if logic_on_rail(topo, logic):
        jr = AWG[P["logic"]["jumper_awg"]] * P["logic"]["jumper_len_m"] * cheap + 2 * rc
        c.R(side_v, "L+", jr, "logic_v")
        c.R("L-", side_g, jr, "logic_g")
    return c


def attach_loads(c, fns, logic_i=None):
    """fns[j] = f(v_terminal) → 舵机 j 的电源电流。"""
    for j, f in enumerate(fns):
        c.F(f"S{j}+", f"S{j}-", f, f"load{j}")
    if logic_i is not None and "L+" in c.idx:
        c.F("L+", "L-", lambda v, i=logic_i: i * np.tanh(max(v, 0.0) / 0.3), "logic")


def metrics(c, n_servo, servo_ch, inj_ch):
    vs = np.array([c.v(f"S{j}+") - c.v(f"S{j}-") for j in range(n_servo)])
    gnd_off = np.array([c.v(f"S{j}-") for j in range(n_servo)])       # 舵机 GND 比板子 GND 高多少
    # 舵机自己那根线上的压降：它插的那一路 V+ 排（对同一路 GND）减舵机端电压
    v_drop = np.array([(c.v(f"V{ch}") - c.v(f"G{ch}")) - vs[j] for j, ch in enumerate(servo_ch[:n_servo])])
    cur = c.currents()
    pin = {t: abs(i) for t, i, _ in cur if t.startswith(("inj_pin", "y_plug", "servo"))}
    i_src = sum(-i for t, i, _ in cur if t in ("ubec", "buck0", "buck1"))
    fet = [(abs(i), abs(i) ** 2 * R) for t, i, R in cur if t == "fet"]
    rail = [abs(i) for t, i, _ in cur if t in ("rail_v", "rail_g")]
    # 两条物理细条各自的电流 = 各侧等效边带符号求和
    sl = {"A": 0.0, "B": 0.0}
    for t, i, _ in cur:
        if t.startswith("sliver_"):
            sl[t[7]] += i if t.endswith("_f") else -i
    feed = [abs(i) for t, i, _ in cur if t == "feed"]
    out = {
        "v_servo": vs, "gnd_off": gnd_off, "v_drop": v_drop, "i_src": i_src, "pins": pin,
        "v_logic": (c.v("L+") - c.v("L-")) if "L+" in c.idx else None,
        "fet_i": fet[0][0] if fet else 0.0, "fet_w": fet[0][1] if fet else 0.0,
        "rail_i_max": max(rail) if rail else 0.0,
        "sliver_i_max": max(abs(sl["A"]), abs(sl["B"])),      # 较忙的那条细条
        "sliver_i_cross": abs(sl["A"] + sl["B"]),             # 穿过两块铺铜的总电流
        "feed_i": max(feed) if feed else 0.0,
        "v_rail": np.array([c.v(f"V{k}") - c.v(f"G{k}") for k in range(16) if f"V{k}" in c.idx]),
    }
    ins = [c.input_side(t) for t in c.src]
    out["v_in"] = min(x[1] for x in ins)
    out["i_batt"] = sum(x[2] for x in ins)
    out["dropout"] = any(x[3] for x in ins)
    return out


# ------------------------------------------------------------------ 场景
def run_profile(topo, P, plan, corner, sv, tau_Nm, w, ext_awg=26, bat=None):
    """按时间序列的关节力矩（N·m）和角速度（rad/s），每一步解一次网络。
    bat = {"battery_voc": …, "battery_r": …} 时换掉这一组参数默认的电池状态。
    NodeMCU 按峰值电流算（偏保守）；每一步另用 NodeMCU 平均电流再解一次，只记电池电流
    （m["i_batt_logic_avg"]，算续航用）。第二次从同一步峰值那次的解出发（同一个工作点；
    限流电源带恒功率负载时可能有两个解，各自接着上一步走会落到不同的解上），峰值那一组的结果不受影响。
    "跟不上"（占空比到顶）按解出来的舵机端电压判断。"""
    servo_ch, inj_ch = plan
    c = build(topo, P, servo_ch, inj_ch, corner, ext_awg, **(bat or {}))
    has_logic = "L+" in c.idx
    res = []
    x0 = None
    sat_any = False
    for k in range(len(tau_Nm)):
        fns = []
        for j in range(W.N_JOINT):
            fns.append(lambda v, t=tau_Nm[k, j], ww=w[k, j]: sv.steady_current(v, t, ww)[0])
        cc = copy.copy(c)
        cc.nl = list(c.nl)
        attach_loads(cc, fns, P["logic"]["i_peak"])
        x0 = cc.solve(x0)
        m = metrics(cc, W.N_JOINT, servo_ch, inj_ch)
        for j in range(W.N_JOINT):
            sat_any |= sv.steady_current(m["v_servo"][j], tau_Nm[k, j], w[k, j])[1]
        if has_logic:                                   # 同一步，NodeMCU 按平均电流
            ca = copy.copy(c)
            ca.nl = list(c.nl)
            attach_loads(ca, fns, P["logic"]["i_avg"])
            ca.solve(x0)
            m["i_batt_logic_avg"] = sum(ca.input_side(t)[2] for t in ca.src)
        else:                                           # 逻辑电不走这块板（M5）：两者一样
            m["i_batt_logic_avg"] = m["i_batt"]
        res.append(m)
    return res, bool(sat_any)


def axle_load(P):
    return P["robot"]["mass_kg"] * GRAV / P["robot"]["n_axle"]


def run_crawl(topo, P, plan, corner, sv, taus, dphis, period, ext_awg=26, bat=None):
    """蜿蜒步态一个周期。taus 是 N·mm/N，dphis 是 rad/周期。"""
    return run_profile(topo, P, plan, corner, sv, taus * axle_load(P) * 1e-3, dphis / period, ext_awg, bat)


def merge_worst(sums):
    """几组 summarize 结果合成一组：电压取最低、电流/功率取最大、标志取"有"。"""
    out = {}
    for k in sums[0]:
        vals = [s[k] for s in sums]
        if isinstance(vals[0], bool):
            out[k] = any(vals)
        elif isinstance(vals[0], dict):
            keys = set().union(*vals)
            out[k] = {kk: max(v.get(kk, 0.0) for v in vals) for kk in sorted(keys)}
        elif k == "worst_servo":
            continue
        elif any(v is None for v in vals):
            out[k] = None
        elif k.startswith("v_"):
            out[k] = min(vals)
        else:
            out[k] = max(vals)
    i = int(np.argmin([s["v_servo_min"] for s in sums]))
    out["worst_servo"] = sums[i]["worst_servo"]
    return out


def stall_all(topo, P, plan, corner, sv, k, i_rest, ext_awg=26, bat=None):
    """k 个舵机堵住，其余每个 i_rest。12 选 k 的所有放法都算，每一项各取所有放法里的最坏值。
    堵住的舵机自己的端电压：最低时，堵住的里面总有一个在最远处（舵机 10 或 11，线最长；
    T5 两组分开供电时是第一组末端的舵机 5）；另外几个多半是离头最近的几个（它们把板上电压拉低）。
    典型参数下 2–4 个堵住时，另外几个也可能是 6–11 里远处的几个。
    板上 V+、最热进电插针：离头最近的 k 个（0…k−1）一起堵住时最坏（线短、电流大、挤在 3 号进电针旁边）。
    总电流也是这样（k = 6 时总电流最大的放法和 0…5 差约 0.01 A，可以不计）。
    电源到了限流时不一定这样（例如 LM2596 6 个堵住、T2 偏大舵机 8 个堵住）。
    另记放法：rail_set = 板上 V+ 最低；hot_set = 进电插针最热（没有进电插针的接法为 None）；
    sliver_set = GND 板边细铜条电流最大（没有细铜条的接法为 None）。
    stalled_drop_min / max = 堵住的舵机自己那根线上的压降（它那一路 V+ 排减它的端电压），所有放法里最小 / 最大。"""
    servo_ch, inj_ch = plan
    base = build(topo, P, servo_ch, inj_ch, corner, ext_awg, **(bat or {}))
    sums, sets, sliver, drops = [], [], [], []
    for stalled in itertools.combinations(range(W.N_JOINT), k):
        fns = [(lambda v, sv=sv: v / sv.R + sv.i_idle) if j in stalled else (lambda v, i=i_rest: i)
               for j in range(W.N_JOINT)]
        cc = copy.copy(base)
        cc.nl = list(base.nl)
        attach_loads(cc, fns, P["logic"]["i_peak"])
        cc.solve()
        m = metrics(cc, W.N_JOINT, servo_ch, inj_ch)
        sums.append(summarize([m]))
        sets.append(stalled)
        sliver.append(m["sliver_i_max"])
        drops += [m["v_drop"][j] for j in stalled]
    out = merge_worst(sums)
    has_inj = any(s["inj_pin_peak"] or s["y_plug_peak"] for s in sums)
    out["hot_set"] = list(sets[int(np.argmax([s["hot_contact_peak"] for s in sums]))]) if has_inj else None
    out["sliver_set"] = list(sets[int(np.argmax(sliver))]) if max(sliver) > 0 else None
    out["rail_set"] = list(sets[int(np.argmin([s["v_rail_min"] for s in sums]))])
    out["stalled_drop_min"] = round(float(min(drops)), 3)
    out["stalled_drop_max"] = round(float(max(drops)), 3)
    out["i_rest"] = round(float(i_rest), 3)
    return out


def rest_current(P, crawl_summary, topo):
    """堵转时其余舵机的电流：同一组参数下最快高摩擦爬行的平均电流（扣掉逻辑电流），至少 0.25 A。
    逻辑电流只在这种接法真的把 NodeMCU 接在舵机排上时才扣（M5 Servo2 没接，它的 i_src_avg 里本来就没有）。"""
    i_log = P["logic"]["i_peak"] if logic_on_rail(topo) else 0.0
    return max(0.25, (crawl_summary["i_src_avg"] - i_log) / W.N_JOINT)


def run_steady(topo, P, plan, corner, fns, ext_awg=26, logic_i=None, bat=None):
    servo_ch, inj_ch = plan
    c = build(topo, P, servo_ch, inj_ch, corner, ext_awg, **(bat or {}))
    attach_loads(c, fns, P["logic"]["i_peak"] if logic_i is None else logic_i)
    c.solve()
    return metrics(c, W.N_JOINT, servo_ch, inj_ch)


def run_startup(topo, P, plan, corner, sv, moves_deg, starts_s, t_end, dt=0.001, ext_awg=26, bat=None):
    """上电：舵机 j 在 starts_s[j] 收到第一个脉宽，要转 moves_deg[j] 度。"""
    servo_ch, inj_ch = plan
    base = build(topo, P, servo_ch, inj_ch, corner, ext_awg, **(bat or {}))
    n = W.N_JOINT
    th = np.zeros(n)
    w = np.zeros(n)
    phase = np.array(["wait"] * n, dtype=object)
    target = np.radians(np.abs(moves_deg))
    hist = []
    x0 = None
    t = 0.0
    while t <= t_end + 1e-9:
        fns = []
        for j in range(n):
            if phase[j] == "wait" and t >= starts_s[j]:
                phase[j] = "acc" if target[j] > 0 else "hold"
            if phase[j] == "acc":
                fns.append(lambda v, ww=w[j]: max((v - sv.ke * ww) / sv.R, 0.0) + sv.i_idle)
            elif phase[j] in ("hold", "brake"):
                fns.append(lambda v: sv.i_idle)
            else:                                        # 还没收到脉宽：不出力
                fns.append(lambda v: 0.002)
        cc = copy.copy(base)
        cc.nl = list(base.nl)
        attach_loads(cc, fns, P["logic"]["i_peak"])
        x0 = cc.solve(x0)
        m = metrics(cc, n, servo_ch, inj_ch)
        m["t"] = t
        hist.append(m)
        # 机械状态往前走一步
        for j in range(n):
            v = m["v_servo"][j]
            if phase[j] == "acc":
                w_ss = max((v - sv.i_noload * sv.R) / sv.ke, 0.0)
                w[j] += (w_ss - w[j]) * dt / sv.tau_m
                th[j] += w[j] * dt
                if th[j] >= target[j] - w[j] * sv.tau_m:  # 留出刹车距离
                    phase[j] = "brake"
            elif phase[j] == "brake":
                w[j] -= w[j] * dt / sv.tau_m
                th[j] += w[j] * dt
                if w[j] < 0.05:
                    phase[j] = "hold"
        t += dt
    return hist


# ------------------------------------------------------------------ 走线孔
# 三芯扁平舵机线外形（宽, 厚）mm：22/26AWG 是 HobbyKing 线盘的标称值，24AWG 是两者插值（没找到出处）
RIBBON_MM = {22: (4.55, 1.50), 24: (4.10, 1.35), 26: (3.65, 1.20)}


@functools.lru_cache(maxsize=None)
def _stack_best(rest, win_w):
    if not rest:
        return 0.0
    (w0, t0), others = rest[0], rest[1:]
    h = t0 + _stack_best(others, win_w)                  # 第一根单独一层
    for i, (w1, t1) in enumerate(others):                # 或者和另一根并排
        if w0 + w1 <= win_w:
            h = min(h, max(t0, t1) + _stack_best(others[:i] + others[i + 1:], win_w))
    return h


def stack_height(cables, win_w):
    """一个孔里扁线平铺的最小叠高：每层放 1 根，或宽度加起来不超过孔宽的 2 根（3 根放不下）。"""
    return _stack_best(tuple(sorted(cables, reverse=True)), win_w)


def window_fill(P, ext_awg):
    """每节两个走线孔（7.9×7.3）：后面所有舵机的线分到两个孔里，按最省高度的分法和并排方式平铺，
    看叠多高、还剩多少让插头穿过去。两个孔的所有分法都试（不一定平均分）；先试平均分，
    一样高时保留平均分。split = 两个孔各几根，per_window = 多的那个孔几根。"""
    win_w, win_h = 7.9, 7.3
    rows = []
    for k in range(W.N_JOINT + 1):                      # 第 k 节（0 = 头）的孔：后面所有舵机的线都要过
        cables = []
        for j in range(W.N_JOINT):
            if j + 1 <= k:
                continue
            dist = (j + 1 - k) * P["layout"]["pitch_m"]     # 离舵机 lead_len 以内是自带线，再远是延长线
            cables.append(RIBBON_MM[P["servo_lead"]["awg"]] if dist <= P["servo_lead"]["len_m"]
                          else RIBBON_MM[ext_awg])
        n = len(cables)
        best = (1e9, 0.0, 0.0, 0, 0)
        for size in sorted(range(n + 1), key=lambda s: (abs(2 * s - n), -s)):   # 两个孔怎么分最省：先平均分
            for left in itertools.combinations(range(n), size):
                a = stack_height([cables[i] for i in left], win_w)
                b = stack_height([cables[i] for i in range(n) if i not in left], win_w)
                if max(a, b) < best[0] - 1e-9:
                    best = (max(a, b), a, b, size, n - size)
        height = best[0] if n else 0.0
        rows.append({"piece": k, "n_cables": n, "per_window": max(best[3], best[4]), "split": [best[3], best[4]],
                     "stack_mm": round(height, 2), "free_mm": round(win_h - height, 2),
                     "fill_area": round(sum(w * t for w, t in cables) / 2 / (win_w * win_h), 2)})
    return rows


# ------------------------------------------------------------------ 主程序
PLANS = {
    "2路注入(3,11)": ([0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14], [3, 11]),
    "4路注入(3,7,11,15)": ([0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14], [3, 11, 7, 15]),
    "端子台": ([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], []),
    "M5 两组各6路": ([0, 1, 2, 3, 4, 5, 8, 9, 10, 11, 12, 13], []),
}


def summarize(ms):
    """把一串 metrics（时间序列）归成最坏值。"""
    vmin = min(m["v_servo"].min() for m in ms)
    jmin = int(np.argmin(min(ms, key=lambda m: m["v_servo"].min())["v_servo"]))
    pins = {}
    for m in ms:
        for k, v in m["pins"].items():
            pins[k] = max(pins.get(k, 0.0), v)
    inj = {k: round(v, 2) for k, v in pins.items() if k.startswith("inj_pin_v")}
    yplug = {k: round(v, 2) for k, v in pins.items() if k.startswith("y_plug_v")}
    servo_pin = max((v for k, v in pins.items() if k.startswith("servo") and k.endswith("_v")), default=0.0)
    i_src = np.array([m["i_src"] for m in ms])
    vl = [m["v_logic"] for m in ms if m["v_logic"] is not None]
    out = {
        "v_servo_min": round(float(vmin), 3), "worst_servo": jmin,
        "v_rail_min": round(float(min(m["v_rail"].min() for m in ms)), 3),
        "v_logic_min": round(float(min(vl)), 3) if vl else None,
        "i_src_peak": round(float(i_src.max()), 2), "i_src_avg": round(float(i_src.mean()), 2),
        "i_src_rms": round(float(np.sqrt((i_src**2).mean())), 2),
        "inj_pin_peak": inj, "y_plug_peak": yplug,
        "hot_contact_peak": round(float(max(list(inj.values()) + list(yplug.values()), default=0.0)), 2),
        "servo_pin_peak": round(float(servo_pin), 2),
        "fet_w_peak": round(float(max(m["fet_w"] for m in ms)), 2),
        "fet_w_avg": round(float(np.mean([m["fet_w"] for m in ms])), 2),
        "gnd_off_max": round(float(max(m["gnd_off"].max() for m in ms)), 3),
        "rail_i_max": round(float(max(m["rail_i_max"] for m in ms)), 2),
        "v_in_min": round(float(min(m["v_in"] for m in ms)), 3),
        "sliver_i_peak": round(float(max(m["sliver_i_max"] for m in ms)), 2),
        "sliver_i_rms": round(float(np.sqrt(np.mean([m["sliver_i_max"] ** 2 for m in ms]))), 2),
        "sliver_cross_peak": round(float(max(m["sliver_i_cross"] for m in ms)), 2),
        "feed_i_peak": round(float(max(m["feed_i"] for m in ms)), 2),
        "i_batt_peak": round(float(max(m["i_batt"] for m in ms)), 2),
        "i_batt_avg": round(float(np.mean([m["i_batt"] for m in ms])), 2),
        "dropout": bool(any(m["dropout"] for m in ms)),
        # 舵机自己那根线上的压降（它那一路 V+ 排减端电压），所有舵机、所有时刻里最大的
        "lead_drop_max": round(float(max(m["v_drop"].max() for m in ms)), 3),
    }
    if all("i_batt_logic_avg" in m for m in ms):        # 爬行、伸缩：NodeMCU 按平均电流时的电池平均电流
        out["i_batt_avg_logic_avg"] = round(float(np.mean([m["i_batt_logic_avg"] for m in ms])), 2)
    return out


TOPOS = {
    "T1 端子台进电（克隆板）": ("terminal", "端子台"),
    "T1' 端子台进电（正品板，有 MOS 管）": ("terminal_fet", "端子台"),
    "T2 UBEC两个插头直接插3、11": ("inject", "2路注入(3,11)"),
    "T3 Y线+双头线分到4路（全买现成）": ("inject_y", "4路注入(3,7,11,15)"),
    "T3s UBEC输出线板外焊成4个插头": ("inject4", "4路注入(3,7,11,15)"),
    "T5 M5Stack Servo2(5V)": ("m5", "M5 两组各6路"),
    "T6 自画板(参考)": ("custom", "端子台"),
    "T7 2S电池直接供电(7–8.4V)": ("direct2s", "4路注入(3,7,11,15)"),
    "T0 原版LM2596 5.5V/3.6A": ("lm2596", "4路注入(3,7,11,15)"),
}
RECOMMENDED = "T3s UBEC输出线板外焊成4个插头"
STALL_KS = (1, 2, 4, 6, 8, 12)                          # 堵转个数（每种都算 12 选 k 的所有放法）


def fastest_period(P, amp_deg=None):
    """新固件的蜿蜒步态：关节角速度 A·ω ≤ 0.9 × 限速，角加速度 A·ω² ≤ 0.9 × 加速度限制（A 单位度，ω rad/s）。
    振幅大时速度先顶到，振幅小（< 约 28°）时加速度先顶到。"""
    a = P["gait"]["amp_deg"] if amp_deg is None else amp_deg
    fw = P["firmware"]
    w = min(0.9 * fw["max_deg_per_s"] / a, np.sqrt(0.9 * fw["max_deg_per_s2"] / a))
    return round(2 * np.pi / w, 3 if amp_deg is not None else 2)


def scenarios(topo, P, plan, corner, sv, loads, conc, ext_awg=26, full=True, trace=None, bat=None, ext_loads=None):
    """一种接法、一组参数下跑全部场景，返回 {场景: 最坏值}。"""
    r = {}
    if full and ext_loads:
        ss = []
        for (amp, wl), (taus, dphis) in ext_loads.items():
            per = fastest_period(P, amp)
            ms, sat = run_crawl(topo, P, plan, corner, sv, taus, dphis, per, ext_awg, bat)
            sm = summarize(ms)
            sm["servo_saturated"] = sat
            r[f"爬行 极端 振幅{amp:g} 波长{wl:g} 周期{per:g}s"] = sm
            if wl >= 1.0:
                ss.append(sm)
        r["爬行 极端参数（App 能调到的最坏）"] = merge_worst(ss)
    tf = fastest_period(P)
    periods = (6.0, 3.0, tf) if full else (tf,)
    for sname, (taus, dphis) in loads.items():
        if not full and sname != list(loads)[-1]:
            continue
        for period in periods:
            ms, sat = run_crawl(topo, P, plan, corner, sv, taus, dphis, period, ext_awg, bat)
            s = summarize(ms)
            s["servo_saturated"] = sat
            r[f"爬行 {sname} 周期{period:g}s"] = s
    for sname, variants in conc.items():
        if not full and sname != list(conc)[-1]:
            continue
        ss = []
        for taus, dphi in variants:
            ms, sat = run_profile(topo, P, plan, corner, sv, taus * axle_load(P) * 1e-3, dphi, ext_awg, bat)
            s = summarize(ms)
            s["servo_saturated"] = sat
            ss.append(s)
        r[f"伸缩前进(concertina) {sname}"] = merge_worst(ss)
    # 堵转：k 个舵机堵住（所有放法取最坏），其余按同组参数最快高摩擦爬行的平均电流
    i_rest = rest_current(P, r[f"爬行 {list(loads)[-1]} 周期{tf:g}s"], topo)
    for k in STALL_KS:
        r[f"堵转 {k} 个"] = stall_all(topo, P, plan, corner, sv, k, i_rest, ext_awg, bat)
    # 上电：每个舵机都要转 60°（最坏），12 个同时 vs 固件依次启动（间隔 0.4 s）
    moves = np.full(W.N_JOINT, 60.0)
    h_sim = run_startup(topo, P, plan, corner, sv, moves, np.zeros(W.N_JOINT), 0.40, ext_awg=ext_awg, bat=bat)
    h_stg = run_startup(topo, P, plan, corner, sv, moves, np.arange(W.N_JOINT) * 0.4, 0.4 * 11 + 0.4,
                        dt=0.002, ext_awg=ext_awg, bat=bat)
    r["上电 12个同时"] = summarize(h_sim)
    r["上电 依次(间隔0.4s)"] = summarize(h_stg)
    # 步态突然开始（没有振幅渐变）：每个舵机从直线跳到 A·sin(相位)
    gait = P["gait"]
    beta = gait["wl"] * 2 * np.pi / (W.N_JOINT - 1)
    jump = np.abs(gait["amp_deg"] * np.sin(-np.arange(W.N_JOINT) * beta))
    r["步态突然开始"] = summarize(run_startup(topo, P, plan, corner, sv, jump, np.zeros(W.N_JOINT), 0.4,
                                          ext_awg=ext_awg, bat=bat))
    if trace is not None:
        trace.update({
            "t": [round(m["t"], 4) for m in h_sim],
            "i_sim": [round(m["i_src"], 3) for m in h_sim],
            "v_logic_sim": [round(m["v_logic"], 3) if m["v_logic"] is not None else None for m in h_sim],
            "v_servo_min_sim": [round(float(m["v_servo"].min()), 3) for m in h_sim],
            "t_stg": [round(m["t"], 4) for m in h_stg],
            "i_stg": [round(m["i_src"], 3) for m in h_stg],
            "v_logic_stg": [round(m["v_logic"], 3) if m["v_logic"] is not None else None for m in h_stg],
            "v_servo_min_stg": [round(float(m["v_servo"].min()), 3) for m in h_stg],
            "v_in_sim": [round(float(m["v_in"]), 3) for m in h_sim],
            "v_in_stg": [round(float(m["v_in"]), 3) for m in h_stg],
        })
    return r


def crawl_rest_current(topo, P, plan, corner, sv, loads, ext_awg=26, bat=None):
    """同组参数下最快高摩擦爬行 → 堵转时其余舵机的电流（和 scenarios() 里的算法一样）。"""
    tf = fastest_period(P)
    taus, dphis = loads[list(loads)[-1]]
    ms, _ = run_crawl(topo, P, plan, corner, sv, taus, dphis, tf, ext_awg, bat)
    return rest_current(P, summarize(ms), topo)


def stall_only(topo, P, plan, corner, sv, loads, ext_awg=26, bat=None):
    """只算堵转（所有放法取最坏，其余舵机按同组参数爬行平均电流），用于"电流最坏"那一组。"""
    i_rest = crawl_rest_current(topo, P, plan, corner, sv, loads, ext_awg, bat)
    return {f"堵转 {k} 个": stall_all(topo, P, plan, corner, sv, k, i_rest, ext_awg, bat) for k in STALL_KS}


def contact_scatter(topo, P, plan, corner, sv, i_rest, ext_awg=26, bat=None, stalled=(0, 1, 2, 3),
                    r_good=0.010, r_bad=0.030):
    """进电插头接触电阻不一样（Harwin M20 新件 ≤ 20 mΩ、老化后 ≤ 30 mΩ，一批里能差 2–3 倍）：
    离头最近的 4 个舵机堵住，其余每个 i_rest。
    equal_A = 所有触点都按这组参数的接触电阻（和"堵转 4 个"同一个模型）时最热的进电插针（板上排针那一头）；
    uneven_A = 一个进电插头 r_good、其余 r_bad，轮流让每个插头当好的那个，取最热插针最大的那种；
    good_pin = 那时好的那个插头插的通道；v_rail_min = 那时板上 V+ 最低。
    只改插头插在板上排针的那个触点（V+、GND 各一个）；T3 Y 线母座和 UBEC 插头之间的触点不变。"""
    servo_ch, inj_ch = plan
    rc = P["contact_ohm"][corner]
    fns = [(lambda v, sv=sv: v / sv.R + sv.i_idle) if j in stalled else (lambda v, i=i_rest: i)
           for j in range(W.N_JOINT)]

    def hottest(rmap):
        c = build(topo, P, servo_ch, inj_ch, corner, ext_awg, **(bat or {}))
        if rmap:
            c.res = [(a, b, R + rmap[int(t.split("_")[2][1:])] - rc if t.startswith("inj_pin_") else R, t)
                     for a, b, R, t in c.res]
        attach_loads(c, fns, P["logic"]["i_peak"])
        c.solve()
        m = metrics(c, W.N_JOINT, servo_ch, inj_ch)
        return max(v for t, v in m["pins"].items() if t.startswith("inj_pin_v")), float(m["v_rail"].min())

    equal, _ = hottest(None)
    worst = None
    for good in inj_ch:
        i_hot, v_rail = hottest({ch: (r_good if ch == good else r_bad) for ch in inj_ch})
        if worst is None or i_hot > worst[0]:
            worst = (i_hot, good, v_rail)
    return {"equal_A": round(float(equal), 2), "uneven_A": round(float(worst[0]), 2), "good_pin": int(worst[1]),
            "v_rail_min": round(worst[2], 3)}


def main(out_json, fig_path=None):
    P = PARAMS
    results = {"params": P, "cables": cable_lengths(P)}
    gait = P["gait"]
    loads = {name: gait_loads(s, gait["amp_deg"], gait["wl"]) for name, s in P["surfaces"].items()}
    surf_hi = P["surfaces"][list(P["surfaces"])[-1]]
    ext_loads = {(a, wl): gait_loads(surf_hi, a, wl) for a, wl in P["firmware"]["extreme_gaits"]}
    # 伸缩前进：原版约 143°/s；新固件关键帧梯形速度，巡航最高 0.9 × 250 = 225°/s。两种都算，取最坏
    kf_w = P["firmware"]["kf_limit_fraction"] * P["firmware"]["max_deg_per_s"]
    conc = {name: [concertina_loads(s, 143.0), concertina_loads(s, kf_w)] for name, s in P["surfaces"].items()}
    nl = axle_load(P)
    results["joint_torque_kgcm"] = {
        **{f"蜿蜒 {name}": {"max": round(float(np.abs(t).max() * nl * 1e-3 / KGCM), 2),
                            "rms": round(float(np.sqrt((t**2).mean()) * nl * 1e-3 / KGCM), 2)}
           for name, (t, d) in loads.items()},
        **{f"伸缩 {name}": {"max": round(float(max(np.abs(t).max() for t, d in vs) * nl * 1e-3 / KGCM), 2)}
           for name, vs in conc.items()},
    }
    print("关节力矩", results["joint_torque_kgcm"], flush=True)

    servos = {k: Servo(**v) for k, v in P["servo"].items()}
    results["servo_model"] = {k: {"R_ohm": round(s.R, 3), "kt_Nm_per_A": round(s.kt, 3), "ke_V_per_rad_s": round(s.ke, 3),
                                  "w_noload_rad_s": round(s.w_nl, 2)} for k, s in servos.items()}
    out = {}
    traces = {}
    for tname, (topo, plan_name) in TOPOS.items():
        plan = PLANS[plan_name]
        out[tname] = {}
        for corner in ("typ", "high"):
            tr = {} if (corner == "typ" and tname in (RECOMMENDED, "T1 端子台进电（克隆板）")) else None
            out[tname][corner] = scenarios(topo, P, plan, corner, servos[corner], loads, conc, trace=tr,
                                           ext_loads=ext_loads)
            if tr is not None:
                traces[tname] = tr
            print(tname, corner, {k: (v["v_rail_min"], v["i_src_peak"]) for k, v in out[tname][corner].items()},
                  flush=True)
    results["topologies"] = out
    results["startup_trace"] = {RECOMMENDED: traces[RECOMMENDED], **{k: v for k, v in traces.items() if k != RECOMMENDED}}
    topo, plan_name = TOPOS[RECOMMENDED]
    plan = PLANS[plan_name]
    # 推荐接法换成粗一点的 22AWG 延长线（走线孔可能塞不下）对比一下
    results["recommended_22awg"] = {
        corner: scenarios(topo, P, plan, corner, servos[corner], loads, conc, ext_awg=22, full=False)
        for corner in ("typ", "high")}
    # 电池状态：推荐接法，典型元件参数，电池从满电到过放、内阻新 / 旧
    sweep = {}
    bt = P["battery"]
    for state, voc in bt["voc"].items():
        for rlab, rb in (("新电池", bt["r_int_ohm"]["typ"]), ("旧电池", bt["r_int_ohm"]["high"])):
            r = scenarios(topo, P, plan, "typ", servos["typ"], loads, conc, full=False,
                          bat={"battery_voc": voc, "battery_r": rb})
            sweep[f"{state} {voc} V，{rlab}"] = r
            print("电池", state, rlab, {k: (v["v_rail_min"], v["v_in_min"]) for k, v in r.items()}, flush=True)
    results["battery_sweep"] = sweep
    # 报警电压设低了会怎样：偏大舵机那组（high）、旧电池用到每节 3.5 V（过放档）
    alarm = {}
    for rlab, rb in (("新电池", bt["r_int_ohm"]["typ"]), ("旧电池", bt["r_int_ohm"]["high"])):
        voc = bt["voc"]["过放"]
        r = stall_only(topo, P, plan, "high", servos["high"], loads, bat={"battery_voc": voc, "battery_r": rb})
        alarm[f"过放 {voc} V，{rlab}"] = r["堵转 4 个"]
        print("报警点", rlab, {k: (v["v_rail_min"], v["v_logic_min"]) for k, v in r.items()}, flush=True)
    results["battery_alarm"] = {"note": "推荐接法、偏大舵机（high 那组接线和接触），电池每节 3.5 V，最近 4 个堵住（所有放法取最坏）",
                                **alarm}
    # 换不同大小的电池（推荐接法）：整机质量跟着电池变，内阻按这一档电池；续航按最快高摩擦爬行时的电池平均电流
    opts = {}
    k_fast = f"爬行 {list(loads)[-1]} 周期{fastest_period(P):g}s"
    for o in P["battery_options"]:
        P2 = copy.deepcopy(P)
        P2["robot"]["mass_kg"] = P["robot"]["mass_kg"] + (o["mass_g"] - bt["mass_g"]) / 1000.0
        P2["battery"]["r_int_ohm"] = dict(o["r_int_ohm"])
        row = {k: o[k] for k in ("capacity_mah", "mass_g", "size_mm", "r_int_ohm", "bay")}
        row["mass_kg"] = round(P2["robot"]["mass_kg"], 4)
        for corner in ("typ", "high"):
            r = scenarios(topo, P2, plan, corner, servos[corner], loads, conc, full=False)
            i_avg = r[k_fast]["i_batt_avg_logic_avg"]
            row[corner] = {"i_batt_avg_crawl": i_avg,
                           "run_min": round(o["capacity_mah"] / 1000.0 * bt["usable_fraction"] / i_avg * 60.0, 1),
                           "scen": r}
        opts[o["name"]] = row
        print("电池选项", o["name"], {c: (row[c]["run_min"], row[c]["scen"]["堵转 4 个"]["v_rail_min"],
                                         row[c]["scen"]["堵转 4 个"]["v_logic_min"]) for c in ("typ", "high")}, flush=True)
    results["battery_options"] = {"note": "推荐接法；续航 = 容量 × 可用比例 / 最快高摩擦爬行时电池平均电流（NodeMCU 按平均电流）；"
                                          "typ = 典型舵机 + 电池一半电量 + 这一档的典型内阻，high = 偏大舵机 + 该充电 + 这一档的偏大内阻",
                                  "usable_fraction": bt["usable_fraction"], **opts}
    # 电流最坏：偏大舵机 + 满电新电池 + 典型接线。high 那组电池弱，UBEC 进压差把堵转电流限住了，
    # 所以插针、插头、细条的最大电流要单独算这一组（只算堵转）。
    cw = {}
    for tname, (tp, pn) in TOPOS.items():
        if tname.startswith(("T5", "T0", "T6")):
            continue
        r = stall_only(tp, P, PLANS[pn], "typ", servos["high"], loads,
                       bat={"battery_voc": bt["voc"]["满电"], "battery_r": bt["r_int_ohm"]["typ"]})
        cw[tname] = r
        print("电流最坏", tname, {k: (v["v_rail_min"], v["i_src_peak"], v.get("hot_contact_peak"),
                                    v.get("sliver_i_peak")) for k, v in r.items()}, flush=True)
    results["current_worst"] = {"note": f"偏大舵机（3.3 A 堵转）+ 满电 8.4 V 新电池（{bt['r_int_ohm']['typ'] * 1000:.0f} mΩ）"
                                        "+ 典型接线，只算堵转",
                                "topologies": cw}
    # 进电插头接触电阻不一样：最近 4 个堵住，一个插头 10 mΩ、其余 30 mΩ（见 contact_scatter()）
    k_crawl = f"爬行 {list(loads)[-1]} 周期{fastest_period(P):g}s"
    cs = {}
    for tname in ("T2 UBEC两个插头直接插3、11", "T3 Y线+双头线分到4路（全买现成）", RECOMMENDED,
                  "T7 2S电池直接供电(7–8.4V)"):
        tp, pn = TOPOS[tname]
        cs[tname] = {}
        for setting in ("typ", "high", "current_worst"):
            if setting == "current_worst":
                corner, sv, bat = "typ", servos["high"], {"battery_voc": bt["voc"]["满电"],
                                                          "battery_r": bt["r_int_ohm"]["typ"]}
                i_rest = crawl_rest_current(tp, P, PLANS[pn], corner, sv, loads, bat=bat)
            else:
                corner, sv, bat = setting, servos[setting], None
                i_rest = rest_current(P, out[tname][corner][k_crawl], tp)
            cs[tname][setting] = contact_scatter(tp, P, PLANS[pn], corner, sv, i_rest, bat=bat)
        print("插头接触电阻不一样", tname, cs[tname], flush=True)
    results["contact_scatter"] = cs
    results["fastest_period_s"] = fastest_period(P)
    results["recommended"] = {"name": RECOMMENDED, "servo_ch": plan[0], "inj_ch": sorted(plan[1]), "ext_awg": 26,
                              # UBEC 第 p 根输出线焊出的两个插头（和 build() 里 inject4 的分法一致）
                              "inj_groups": [sorted(plan[1][p::2]) for p in range(2)]}
    results["plug_mm"] = {"w": 7.90, "t": 2.75, "t_latch": 3.5, "len": 14.0,
                          "note": "Pololu JR 母头外壳图纸；卡扣斜坡另加约 0.5–1 mm。TBSK20 的插头要实测"}
    # 走线孔
    results["window_fill"] = {f"{a}AWG 延长线": window_fill(P, a) for a in (22, 24, 26)}
    # TBSK20 自带线如果是 22AWG（没量过，默认按 24AWG 估）
    P22 = copy.deepcopy(P)
    P22["servo_lead"]["awg"] = 22
    results["window_fill_own22"] = {f"{a}AWG 延长线": window_fill(P22, a) for a in (24, 26)}
    json.dump(results, open(out_json, "w", encoding="utf-8"), ensure_ascii=False, indent=1,
              default=lambda o: o.tolist() if isinstance(o, np.ndarray) else str(o))
    print("写好", out_json)
    return results


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
