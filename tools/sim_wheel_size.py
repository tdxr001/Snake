"""蛇形机器人：轮子直径对爬行速度的影响（准静态各向异性摩擦模型）。

模型（蛇在平地上很慢，惯性忽略，每一时刻外力合力、合力矩为 0）：
  - 13 节：头 + 11 节身体（8 main + 3 battery）+ 尾，12 个关节，节距 85 mm
  - 14 根轮轴，每根承担相同的重量 N；轮轴位置按 STL 实测：
      身体节：前关节后方 48.28 mm；头节：关节前方 36.72 / 134.72 mm；尾节（缺 STL）按身体节估
  - 每个轮子的摩擦力：沿滚动方向最大 μ_f·N，侧向最大 μ_t·N（椭圆摩擦极限，最大耗散原理）
      μ_f = μ_axle·r_axle/R + δ/R   （轴孔摩擦 + 滚动阻力，R 越大越小）
  - 肚皮拖地：离地间隙 c 小于"地面不平 + 零件翘曲"（正态，σ）时，按概率 P(X>c) 的比例
      把重量转到肚皮上，肚皮是各向同性摩擦 μ_belly（PLA）
  - 步态：蛇形曲线 φ_j(t) = A·sin(2πt/T − j·β)
所有摩擦参数都是估计值，结果看相对趋势，不是绝对速度。
"""
import json, sys
import numpy as np
from math import erf, sqrt


L = 85.0
N_JOINT = 12
AXLE_Z, BOTTOM = -1.72, -5.0


def perp(v):
    return np.stack([-v[..., 1], v[..., 0]], axis=-1)


def u(th):
    return np.stack([np.cos(th), np.sin(th)], axis=-1)


def contacts(B0, th0, phi):
    """返回每个轮轴接触点位置、所属节的朝向、所属节号。头节用其后关节 B0 和朝向 th0 定位。"""
    ths = th0 + np.concatenate([[0.0], np.cumsum(phi)])          # 13 节朝向（指向头部）
    pts, heads, link = [], [], []
    for d in (36.72, 134.72):                                     # 头节两根轴
        pts.append(B0 + d * u(ths[0])); heads.append(ths[0]); link.append(0)
    F = B0.copy()
    joints = [B0.copy()]
    for k in range(1, 13):                                        # 身体 11 节 + 尾
        pts.append(F - 48.28 * u(ths[k])); heads.append(ths[k]); link.append(k)
        F = F - L * u(ths[k])
        joints.append(F.copy())
    return np.array(pts), np.array(heads), np.array(link), np.array(joints[:-1])


def solve_body_velocity(r, v_shape, tdir, mu_f, mu_t, f_belly, mu_belly, eps, x0):
    """求整条蛇的刚体速度 x = (vx, vy, ω)，使所有摩擦力合力、合力矩为 0。

    摩擦按最大耗散原理：轮子的摩擦力落在半轴为 μ_f·N（滚动方向）、μ_t·N（侧向）的椭圆上，
    肚皮是半径 μ_belly·N 的圆。总耗散功率 D(x) 是凸函数，梯度为 0 处正好力、力矩平衡，
    所以用带回溯的牛顿法求最小值，唯一且稳定收敛。
    """
    ndir = perp(tdir)
    w = 1.0 - f_belly
    Jr = perp(r)                                       # ∂v/∂ω

    def parts(x):
        v = x[:2] + x[2] * Jr + v_shape
        vt = (v * tdir).sum(1); vn = (v * ndir).sum(1)
        s = np.sqrt(mu_f**2 * vt**2 + mu_t**2 * vn**2 + eps**2)
        sb = np.sqrt((v**2).sum(1) + eps**2)
        return v, vt, vn, s, sb

    def D(x):
        v, vt, vn, s, sb = parts(x)
        return (w * s).sum() + (f_belly * mu_belly * sb).sum()

    x = x0.copy()
    for _ in range(60):
        v, vt, vn, s, sb = parts(x)
        a = mu_f**2 * vt[:, None] * tdir + mu_t**2 * vn[:, None] * ndir     # 椭圆律下 -F/w 的方向
        gv = w * a / s[:, None] + f_belly * mu_belly * v / sb[:, None]      # ∂D/∂v_i（= -摩擦力）
        grad = np.array([gv[:, 0].sum(), gv[:, 1].sum(), (gv * Jr).sum()])
        Hs = np.zeros((3, 3))
        for i in range(len(r)):
            M = mu_f**2 * np.outer(tdir[i], tdir[i]) + mu_t**2 * np.outer(ndir[i], ndir[i])
            Hi = w * (M / s[i] - np.outer(a[i], a[i]) / s[i]**3)
            Hi += f_belly * mu_belly * (np.eye(2) / sb[i] - np.outer(v[i], v[i]) / sb[i]**3)
            Ji = np.c_[np.eye(2), Jr[i]]
            Hs += Ji.T @ Hi @ Ji
        step = -np.linalg.solve(Hs + 1e-12 * np.eye(3), grad)
        d0, lam = D(x), 1.0
        while D(x + lam * step) > d0 + 1e-4 * lam * grad @ step and lam > 1e-8:
            lam *= 0.5
        x = x + lam * step
        if (np.abs(grad[:2]).sum() < 1e-8 and abs(grad[2]) < 1e-5) or np.abs(lam * step).max() < 1e-12:
            break
    # 收敛判据：残余合力 < 1e-5·N、残余力矩 < 1e-2 N·mm（相对单轮载荷 N=1、力臂 ~1000 mm 都是 1e-5 量级）
    if np.abs(grad[:2]).sum() > 1e-5 or abs(grad[2]) > 1e-2:
        raise RuntimeError(f"Newton did not converge, grad={grad}")
    return x


def solve_gait(mu_f, mu_t, f_belly, mu_belly=0.3, A=np.radians(30), beta=np.radians(30),
               cycles=3, steps=240, eps=0.05, return_torque=False):
    T = 1.0
    dt = T / steps
    B0, th0 = np.zeros(2), 0.0
    g = np.zeros(3)
    com_hist, th_hist = [], []
    tau_max = 0.0                                # 单位：N·mm / （每根轴的载荷 N）
    for s in range(cycles * steps + 1):
        t = s * dt
        phi = A * np.sin(2 * np.pi * t / T - np.arange(N_JOINT) * beta)
        dphi = A * 2 * np.pi / T * np.cos(2 * np.pi * t / T - np.arange(N_JOINT) * beta)
        P, H, link, J = contacts(B0, th0, phi)
        # 形状速度：关节 j 转动会带动 j 之后所有节（link > j）
        v_shape = np.zeros_like(P)
        for j in range(N_JOINT):
            m = link > j
            v_shape[m] += dphi[j] * perp(P[m] - J[j])        # 关节 j 位于 J[j]，连接第 j 和 j+1 节
        g = solve_body_velocity(P - B0, v_shape, u(H), mu_f, mu_t, f_belly, mu_belly, eps, g)
        com_hist.append(P.mean(0)); th_hist.append(th0)
        if s >= steps:                           # 关节力矩：舵机要克服它后面所有轮子的摩擦力矩
            tdir = u(H); ndir = perp(tdir)
            v = g[:2] + g[2] * perp(P - B0) + v_shape
            vt = (v * tdir).sum(1); vn = (v * ndir).sum(1)
            sp = np.sqrt(mu_f**2 * vt**2 + mu_t**2 * vn**2 + eps**2)
            F = -(1 - f_belly) * (mu_f**2 * vt[:, None] * tdir + mu_t**2 * vn[:, None] * ndir) / sp[:, None]
            F -= f_belly * mu_belly * v / np.sqrt((v**2).sum(1) + eps**2)[:, None]
            for j in range(N_JOINT):
                m = link > j
                rr = P[m] - J[j]
                tau_max = max(tau_max, abs((rr[:, 0] * F[m, 1] - rr[:, 1] * F[m, 0]).sum()))
        B0 = B0 + g[:2] * dt
        th0 = th0 + g[2] * dt
    com = np.array(com_hist)
    disp = com[-1] - com[steps]                  # 第 2、3 个周期的净位移（跳过启动）
    fwd = u(np.array(th_hist[steps:])).mean(0)   # 后两个周期头部的平均朝向
    fwd /= np.linalg.norm(fwd)
    speed = float(disp @ fwd / (cycles - 1))     # mm / 周期，正数 = 往头的方向爬
    return (speed, tau_max) if return_torque else speed


def belly_fraction(clearance, sigma):
    """地面起伏 + 零件翘曲按 N(0, σ) 估计，肚皮碰地的比例 P(X > c)。"""
    return 0.5 * (1 - erf(clearance / (sigma * sqrt(2))))


if __name__ == "__main__":
    out = sys.argv[1]
    MU_AXLE, R_AXLE = 0.3, 1.3       # PLA 轴在 PLA 轴孔里，Ø2.6 轴
    SIGMA = 0.4                      # 地面不平 + 底面翘曲 + 关节间隙，标准差 mm（估计）
    cases = {
        "PLA 轮": dict(mu_t=0.30, delta=0.05, lift=0.40),
        "橡胶胎": dict(mu_t=0.80, delta=0.15, lift=0.55),   # O 型圈更软：滚阻更大、被压扁约 0.15
    }
    res = {}
    for name, c in cases.items():
        res[name] = []
        for od in [7.77, 8.5, 9.0, 9.5, 10.0, 11.0, 12.0, 13.0, 14.0, 16.0]:
            R = od / 2
            mu_f = MU_AXLE * R_AXLE / R + c["delta"] / R
            clearance = BOTTOM - (AXLE_Z - R + c["lift"])
            fb = belly_fraction(clearance, SIGMA)
            v = solve_gait(mu_f, c["mu_t"], fb)
            v_clean = solve_gait(mu_f, c["mu_t"], 0.0) if fb > 1e-3 else v
            res[name].append(dict(od=od, mu_f=round(mu_f, 4), clearance=round(clearance, 2),
                                  belly=round(fb, 3), speed=round(v, 2), speed_no_belly=round(v_clean, 2)))
            print(name, res[name][-1], flush=True)
    # 原版 wheels.stl（Ø7.77，轴孔 4.0）：受压后离地 -0.29，基本全靠肚皮
    R = 7.77 / 2
    fb = belly_fraction(-0.29, SIGMA)
    res["原版 wheels.stl"] = dict(od=7.77, belly=round(fb, 3),
                                 speed=round(solve_gait(MU_AXLE * R_AXLE / R + 0.05 / R, 0.30, fb), 2))
    print("原版", res["原版 wheels.stl"])
    # 换一种步态看趋势是否一致（振幅 40°，相位差 40°）
    res["步态2"] = {}
    for name, c in cases.items():
        res["步态2"][name] = []
        for od in [7.77, 9.0, 10.0, 12.0, 14.0]:
            R = od / 2
            mu_f = MU_AXLE * R_AXLE / R + c["delta"] / R
            clearance = BOTTOM - (AXLE_Z - R + c["lift"])
            v = solve_gait(mu_f, c["mu_t"], belly_fraction(clearance, SIGMA), A=np.radians(40), beta=np.radians(40))
            res["步态2"][name].append(dict(od=od, speed=round(v, 2)))
        print("步态2", name, res["步态2"][name], flush=True)
    json.dump(res, open(out, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
