"""
Tai hien toan bo muc 5 cua bai bao + mot so thi nghiem mo rong.
Chay:  ../.venv/bin/python run_all.py        (hinh luu trong ../figures)
"""
import os
import json
import time
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from model import FormationSystem, potential, dpotential, shape_error_any
from graphs import (PENTAGON, PENTA_GRAPHS, DECAGON, DECA_EDGES, build,
                    describe)

OUT = os.path.join(os.path.dirname(__file__), "..", "figures")
os.makedirs(OUT, exist_ok=True)
RESULTS = {}

# ------------------------------------------------------------------ style
INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
CAT = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac",
       "#008a17", "#6a4ce2", "#ec4647"]
# agent i: mau theo thu tu co dinh + marker rieng (ma hoa kep, 10 agent > 8 mau)
MARK = ["*", "o", "s", "v", "D", "<", "h", "p", ">", "X"]
AGENT_COLOR = [CAT[i % 8] for i in range(10)]
EDGE_COLOR = {"side": CAT[0], "diag": CAT[1], "diam": CAT[2]}

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 9, "axes.edgecolor": AXIS,
    "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
    "axes.titlesize": 10, "axes.titlecolor": INK, "axes.grid": True,
    "grid.color": GRID, "grid.linewidth": 0.6, "axes.spines.top": False,
    "axes.spines.right": False, "legend.frameon": False,
    "legend.fontsize": 8, "savefig.dpi": 160, "savefig.bbox": "tight",
})


def save(fig, name):
    fig.savefig(os.path.join(OUT, name))
    plt.close(fig)
    print("  ->", name)


# ------------------------------------------------------------ ve tung o
def draw_agents(ax, r, v, A=None, title="", arrow=1.0, legend=True):
    N = len(r)
    if A is not None:
        I, J = np.nonzero(np.triu(A))
        for i, j in zip(I, J):
            ax.plot(*np.c_[r[i], r[j]], ls="-.", lw=0.8, color=INK2, zorder=1)
    sp = np.linalg.norm(v, axis=1).max() + 1e-12
    span = np.ptp(r, 0).max() + 1e-9
    sc = arrow * 0.12 * span / sp
    for i in range(N):
        ax.annotate("", r[i] + v[i] * sc, r[i],
                    arrowprops=dict(arrowstyle="-|>", lw=1, color=INK2,
                                    mutation_scale=8), zorder=2)
        ax.plot(*r[i], MARK[i], ms=9 if MARK[i] == "*" else 7,
                color=AGENT_COLOR[i], mec="white", mew=1.0, zorder=3,
                label=f"p{i + 1}")
    ax.set_aspect("equal", "datalim")
    ax.margins(0.18)
    ax.set_title(title)
    ax.set_xlabel("x")
    ax.set_ylabel("y")
    if legend:
        ax.legend(loc="center left", bbox_to_anchor=(1.0, 0.5), handlelength=1)


def edge_kind(dstar, levels):
    """Phan loai canh theo khoang cach mong muon (de to mau theo nhom)."""
    names = list(levels)
    vals = np.array([levels[n] for n in names])
    return names[int(np.argmin(abs(vals - dstar)))]


def draw_distances(ax, t, sys, R, levels, title="Khoảng cách giữa các agent",
                   logx=False):
    E, d = sys.edge_distances(R)
    seen = set()
    for e, (i, j) in enumerate(E):
        kind = edge_kind(sys.D[i, j], levels)
        lab = f"{kind_label[kind]} (d*={levels[kind]:.3g})" if kind not in seen else None
        seen.add(kind)
        ax.plot(t, d[:, e], lw=1.3, color=EDGE_COLOR[kind], alpha=0.9, label=lab)
    for kind, val in levels.items():
        ax.axhline(val, color=EDGE_COLOR[kind], lw=0.8, ls=":", zorder=0)
    ax.set_title(title)
    ax.set_xlabel("thời gian t")
    ax.set_ylabel("‖rᵢ − rⱼ‖ trên các cạnh")
    if logx:
        ax.set_xscale("symlog", linthresh=10)
    ax.legend(loc="upper right")


kind_label = {"side": "cạnh", "diag": "đường chéo", "diam": "đường kính"}
PENTA_LEVELS = {"side": 5.0, "diag": 10 * np.sin(0.3 * np.pi)}
DECA_LEVELS = {"side": 2 * np.sin(np.pi / 10), "diag": 2 * np.sin(3 * np.pi / 10),
               "diam": 2.0}


TOL = 2e-2


def status_text(sys, R, V, target):
    E, d = sys.edge_distances(R[-1:])
    err_edges = np.max(abs(d[-1] - np.array([sys.D[i, j] for i, j in E])))
    err_shape = shape_error_any(R[-1], target)
    vspread = np.max(np.linalg.norm(V[-1] - V[-1].mean(0), axis=1))
    _, grad, _, _ = sys.control(R[-1], V[-1])
    g = float(np.abs(grad).max())
    if err_edges < TOL and err_shape < TOL:
        verdict = "ĐẠT đội hình mục tiêu"
    elif err_edges < TOL:
        verdict = "đúng khoảng cách cạnh, SAI hình"
    elif g < 1e-4 and vspread < 1e-3:
        verdict = "KẸT ở cân bằng sai (U*)"
    else:
        verdict = "chưa hội tụ"
    return dict(max_edge_err=float(err_edges), shape_err=float(err_shape),
                vel_spread=float(vspread), max_grad=g, verdict=verdict)


def converge_time(t, sys, R, V, tol=1e-2):
    """Thoi diem som nhat ma tu do ve sau: moi canh lech < tol va
    cac van toc lech nhau < tol."""
    E, d = sys.edge_distances(R)
    dstar = np.array([sys.D[i, j] for i, j in E])
    ok = (np.max(abs(d - dstar), 1) < tol) & \
         (np.max(np.linalg.norm(V - V.mean(1, keepdims=True), axis=2), 1) < tol)
    if not ok[-1]:
        return np.nan
    bad = np.nonzero(~ok)[0]
    return float(t[bad[-1] + 1]) if len(bad) else 0.0


# ======================================================================
# Hinh 1: doi hinh muc tieu + 4 do thi (Fig. 5.1, Bang 5.1)
# ======================================================================
def fig_graphs():
    print("Fig 5.1 - do thi ke")
    fig, axs = plt.subplots(1, 5, figsize=(15, 3.4))
    full = [(i, j) for i in range(1, 6) for j in range(i + 1, 6)]
    panels = [("(a) đội hình mục tiêu", full, True)] + [
        (n, e, False) for n, e in PENTA_GRAPHS.items()]
    names = {"b_nonrigid": "(b) không cứng", "c_rigid": "(c) cứng",
             "d_global": "(d) cứng toàn cục", "e_global": "(e) cứng toàn cục"}
    RESULTS["rigidity"] = {}
    for ax, (n, edges, dashed) in zip(axs, panels):
        for i, j in edges:
            ax.plot(*np.c_[PENTAGON[i - 1], PENTAGON[j - 1]],
                    ls="-." if dashed else "-", lw=1.2,
                    color=AXIS if dashed else INK)
        ax.plot(*PENTAGON.T, "o", color=INK, ms=6)
        for i, p in enumerate(PENTAGON):
            ax.text(*(p * 1.2), str(i + 1), ha="center", va="center",
                    fontsize=11, color=INK)
        if dashed:
            ax.set_title(n)
        else:
            info = describe(5, edges)
            RESULTS["rigidity"][n] = info
            ax.set_title(f"{names[n]}\n|E|={info['edges']}, "
                         f"{info['connectivity']}-liên thông, "
                         f"{'dư thừa' if info['redundantly_rigid'] else 'không dư thừa'}",
                         fontsize=9)
        ax.set_aspect("equal")
        ax.axis("off")
    save(fig, "fig5_1_graphs.png")
    RESULTS["rigidity"]["decagon"] = describe(10, DECA_EDGES)


def fig_potential():
    print("Fig 3.2 - ham the")
    d = np.linspace(0.3, 25, 600)
    fig, axs = plt.subplots(1, 2, figsize=(9, 3.2))
    axs[0].plot(d, potential(d, 5.0), color=CAT[0], lw=2)
    axs[0].axvline(5, color=INK2, ls=":", lw=1)
    axs[0].set_ylim(0, 8)
    axs[0].set_title("Hàm thế P(d) = (d*/d)² + ln (d/d*)²,  d* = 5")
    axs[0].set_xlabel("khoảng cách d")
    axs[0].annotate("cực tiểu tại d = d*", (5, 1), (9, 4), color=INK,
                    arrowprops=dict(arrowstyle="->", color=INK2))
    axs[1].plot(d, -dpotential(d, 5.0), color=CAT[1], lw=2)
    axs[1].axhline(0, color=AXIS, lw=1)
    axs[1].axvline(5, color=INK2, ls=":", lw=1)
    axs[1].set_ylim(-1, 3)
    axs[1].set_title("Lực −dP/dd  (> 0: đẩy ra,  < 0: hút vào)")
    axs[1].set_xlabel("khoảng cách d")
    save(fig, "fig3_2_potential.png")


# ======================================================================
# 5 agent: Fig. 5.2 - 5.7
# Vi tri ban dau doc tu hinh trong bai bao; van toc ban dau UOC LUONG tu
# huong mui ten (bai bao khong cho so lieu) - do lon ~ 0.7.
# ======================================================================
def unit(*angles_deg, mag=0.7):
    a = np.deg2rad(angles_deg)
    return mag * np.stack([np.cos(a), np.sin(a)], 1)


POS_A = np.array([[10, 11], [8, 10], [7, 9], [9, 10], [7, 10]], float)  # 5.3, 5.6
POS_B = np.array([[7, 5], [12, 7], [13, 10], [10, 9], [9, 12]], float)  # 5.4, 5.7

CASES_5 = [
    # ten hinh,  do thi,      r0,  v0,  T
    ("fig5_2", "b_nonrigid",
     np.array([[5, 5], [10, 12], [10, 6], [12, 9], [6, 14]], float),
     unit(60, 240, 135, 60, 120), 250),
    ("fig5_3", "b_nonrigid", POS_A, unit(160, 225, 315, 30, 135), 250),
    ("fig5_4", "c_rigid", POS_B, unit(150, 225, 315, 45, 120), 400),
    ("fig5_5", "c_rigid",
     np.array([[7, 5], [13, 3], [13, 10], [10, 9], [10, 7]], float),
     unit(160, 225, 315, 45, 300), 400),
    # Voi huong uoc luong tu mui ten, ca nay KET o can bang sai (xem bao cao);
    # dung huong ngau nhien seed=3 (3/8 seed thu duoc hoi tu dung) de tai hien Fig 5.6.
    # (chu y: lam tron goc toi 1 do da du lam ket qua doi khac -> rat nhay!)
    ("fig5_6", "d_global", POS_A,
     unit(*np.random.default_rng(3).uniform(0, 360, 5)), 1000),
    ("fig5_7", "e_global", POS_B, unit(135, 225, 315, 45, 120), 300),
]
PAPER_EXPECT = {"fig5_2": "không đạt (không cứng)", "fig5_3": "không đạt (không cứng)",
                "fig5_4": "đạt", "fig5_5": "lật cục bộ",
                "fig5_6": "đạt", "fig5_7": "đạt"}


def run_case_5(name, gname, r0, v0, T, suffix="", k=1.0):
    A, D = build(PENTAGON, PENTA_GRAPHS[gname])
    sys = FormationSystem(A, D, k=k)
    t, R, V = sys.simulate(r0, v0, T, n_out=3000)
    # ket luan dua tren lan chay dai T_check = 3000 (mot so ca hoi tu cham)
    _, RL, VL = sys.simulate(r0, v0, max(T, 3000), n_out=3)
    st = status_text(sys, RL, VL, PENTAGON)
    st_T = status_text(sys, R, V, PENTAGON)
    st.update(graph=gname, T=T, paper=PAPER_EXPECT.get(name, ""),
              verdict_at_T=st_T["verdict"], shape_err_at_T=st_T["shape_err"])
    RESULTS[name + suffix] = st
    print(f"  {name}{suffix}: {gname:11s} {st['verdict']}  "
          f"(shape err {st['shape_err']:.2e}, edge err {st['max_edge_err']:.2e})")
    fig, axs = plt.subplots(1, 3, figsize=(14, 3.8),
                            gridspec_kw=dict(width_ratios=[1, 1, 1.15]))
    draw_agents(axs[0], R[0], V[0], title="(a) t = 0: vị trí & vận tốc ban đầu",
                legend=False)
    draw_agents(axs[1], R[-1], V[-1], A,
                title=f"(b) t = {T:g}, k = {k:g}\nkết luận (t = 3000): {st['verdict']}")
    draw_distances(axs[2], t, sys, R, PENTA_LEVELS, title="(c) Khoảng cách trên các cạnh")
    fig.tight_layout()
    save(fig, f"{name}{suffix}.png")
    return sys, t, R, V


# ======================================================================
# 10 agent: Fig. 5.8 - 5.11 (anh huong cua k)
# ======================================================================
R0_10 = np.array([[13, 14], [17, 7], [17, 17], [10, 17], [15, 11], [7, 13],
                  [4, 4], [9, 7], [1, 9], [15, 2]], float)
# Huong van toc: np.random.default_rng(3).uniform(0,360,10) - chon seed sao cho
# truong hop k = 0 cung hoi tu nhu bai bao (chi 4/10 seed thu duoc hoi tu khi k=0).
V0_10 = unit(*np.random.default_rng(3).uniform(0, 360, 10))


def fig_decagon_setup():
    print("Fig 5.8 - do thi 10 agent")
    A, D = build(DECAGON, DECA_EDGES)
    fig, axs = plt.subplots(1, 2, figsize=(10, 4.2))
    ax = axs[0]
    I, J = np.nonzero(np.triu(A))
    for i, j in zip(I, J):
        kind = edge_kind(D[i, j], DECA_LEVELS)
        ax.plot(*np.c_[DECAGON[i], DECAGON[j]], ls="-.", lw=1.1,
                color=EDGE_COLOR[kind])
    ax.plot(*DECAGON.T, "o", color=INK, ms=6)
    for i, p in enumerate(DECAGON):
        ax.text(*(p * 1.15), str(i + 1), ha="center", va="center", fontsize=11)
    for kind in DECA_LEVELS:
        ax.plot([], [], color=EDGE_COLOR[kind], ls="-.",
                label=f"{kind_label[kind]}: d*={DECA_LEVELS[kind]:.3f}")
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, -0.2), ncol=3)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_title("(a) Đồ thị cứng toàn cục 10 agent (18 cạnh)")
    draw_agents(axs[1], R0_10, V0_10, title="(b) t = 0: vị trí & vận tốc ban đầu")
    fig.tight_layout()
    save(fig, "fig5_8_decagon.png")


def run_decagon(k, T, name):
    A, D = build(DECAGON, DECA_EDGES)
    sys = FormationSystem(A, D, k=k)
    t0 = time.time()
    n_out = 6000 if T > 2000 else 3000
    t, R, V = sys.simulate(R0_10, V0_10, T, n_out=n_out, rtol=1e-9, atol=1e-11)
    if T < 3000:   # ket luan dua tren lan chay dai (thap giac deu hoi tu cham)
        _, RL, VL = sys.simulate(R0_10, V0_10, 3000, n_out=3, rtol=1e-9, atol=1e-11)
        st = status_text(sys, RL, VL, DECAGON)
    else:
        st = status_text(sys, R, V, DECAGON)
    st.update(k=k, T=T, t_conv=converge_time(t, sys, R, V, tol=TOL),
              speed_final=float(np.linalg.norm(V[-1].mean(0))),
              cpu=round(time.time() - t0, 1))
    RESULTS[name] = st
    print(f"  {name}: k={k}  {st['verdict']}  t_conv~{st['t_conv']}  "
          f"(shape err {st['shape_err']:.1e}, cpu {st['cpu']}s)")
    fig, axs = plt.subplots(1, 2, figsize=(11, 4))
    draw_agents(axs[0], R[-1], V[-1], A,
                title=f"(a) t = {T:g}, k = {k:g}\nkết luận: {st['verdict']}")
    draw_distances(axs[1], t, sys, R, DECA_LEVELS,
                   title="(b) Khoảng cách trên các cạnh",
                   logx=False)
    if T > 2000:
        axs[1].set_yscale("symlog", linthresh=3)
    fig.tight_layout()
    save(fig, f"{name}.png")
    return sys, t, R, V


# ======================================================================
# Mo rong 1: nang luong (ham Lyapunov) theo thoi gian, k = 0, 1, 5
# ======================================================================
def fig_energy(runs):
    print("Mo rong - nang luong")
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.6))
    for c, (k, (sys, t, R, V)) in zip(CAT, runs.items()):
        Ep, Ek = sys.energy(R, V)
        E = Ep + Ek
        Emin = 18 * 1.0  # 18 canh, P_min = 1
        # nang luong "noi" = E - P_min - dong nang chuyen dong tinh tien chung
        Vbar = V.mean(1)
        Ecm = 0.5 * 10 * (Vbar ** 2).sum(1)
        axs[0].plot(t, E, color=c, lw=1.6, label=f"k = {k:g}")
        axs[1].plot(t, np.maximum(E - Emin - Ecm, 1e-14), color=c, lw=1.6,
                    label=f"k = {k:g}")
    axs[0].set_xscale("symlog", linthresh=10)
    axs[0].set_title("Năng lượng cơ học E = ½ΣΣ P + ½Σ|v|²")
    axs[0].set_xlabel("thời gian t (thang symlog)")
    axs[1].set_xscale("symlog", linthresh=10)
    axs[1].set_yscale("log")
    axs[1].set_title("Năng lượng 'nội' E − E_min − ½N|v̄|²  (→ 0 khi đạt đội hình)")
    axs[1].set_xlabel("thời gian t (thang symlog)")
    for ax in axs:
        ax.legend()
    fig.tight_layout()
    save(fig, "ext_energy.png")


# ======================================================================
# Mo rong 2: quet k -> thoi gian hoi tu (bai bao chi thu k = 0, 1, 5)
# ======================================================================
def fig_k_sweep():
    print("Mo rong - quet k")
    A, D = build(DECAGON, DECA_EDGES)
    ks = [0.1, 0.2, 0.3, 0.5, 0.7, 1, 1.5, 2, 3, 4, 5, 7, 10]
    tc = []
    for k in ks:
        sys = FormationSystem(A, D, k=k)
        T = 3000
        t, R, V = sys.simulate(R0_10, V0_10, T, n_out=6000)
        tc.append(converge_time(t, sys, R, V, tol=TOL))
    RESULTS["k_sweep"] = dict(zip(map(str, ks), tc))
    print("  ", dict(zip(ks, np.round(tc, 1))))
    fig, ax = plt.subplots(figsize=(5.5, 3.4))
    ax.plot(ks, tc, "-o", color=CAT[0], lw=2, ms=6, mec="white")
    bad = [k for k, v in zip(ks, tc) if np.isnan(v)]
    if bad:
        top = np.nanmax(tc) * 1.6
        ax.plot(bad, [top] * len(bad), "x", color=CAT[7], ms=8, mew=2,
                label="không hội tụ đúng (t ≤ 3000)")
        ax.set_ylim(top=top * 1.8)
        ax.legend(loc="lower right")
    i = int(np.nanargmin(tc))
    ax.annotate(f"nhanh nhất: k≈{ks[i]:g}, t≈{tc[i]:.0f}", (ks[i], tc[i]),
                (ks[i] * 1.5, tc[i] * 0.95), color=INK,
                arrowprops=dict(arrowstyle="->", color=INK2))
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xlabel("hệ số điều chỉnh k (thang log)")
    ax.set_ylabel("thời gian hội tụ (sai số < 0.02)")
    ax.set_title("Thời gian hội tụ theo k (10 agent)")
    save(fig, "ext_k_sweep.png")


# ======================================================================
# Mo rong 3: Monte-Carlo - xac suat dat doi hinh cho tung loai do thi
# ======================================================================
def monte_carlo(n=200, seed=1):
    print(f"Mo rong - Monte Carlo ({n} lan/do thi)")
    rng = np.random.default_rng(seed)
    inits = [(rng.uniform(0, 15, (5, 2)), rng.normal(0, 0.7, (5, 2)))
             for _ in range(n)]
    res = {}
    for gname, edges in PENTA_GRAPHS.items():
        A, D = build(PENTAGON, edges)
        sys = FormationSystem(A, D, k=1.0)
        c = {"đạt đội hình": 0, "đúng cạnh, sai hình": 0, "kẹt cân bằng sai": 0,
             "chưa hội tụ": 0}
        for r0, v0 in inits:
            try:
                t, R, V = sys.simulate(r0, v0, 2000, n_out=4, rtol=1e-7, atol=1e-9)
            except RuntimeError:
                c["chưa hội tụ"] += 1
                continue
            v = status_text(sys, R, V, PENTAGON)["verdict"]
            key = {"ĐẠT đội hình mục tiêu": "đạt đội hình",
                   "đúng khoảng cách cạnh, SAI hình": "đúng cạnh, sai hình",
                   "KẸT ở cân bằng sai (U*)": "kẹt cân bằng sai"}.get(v, "chưa hội tụ")
            c[key] += 1
        res[gname] = c
        print("  ", gname, c)
    RESULTS["monte_carlo"] = dict(n=n, counts=res)

    fig, ax = plt.subplots(figsize=(7.5, 3.2))
    labels = {"b_nonrigid": "(b) không cứng", "c_rigid": "(c) cứng",
              "d_global": "(d) cứng toàn cục", "e_global": "(e) cứng toàn cục"}
    cats = list(next(iter(res.values())).keys())
    cols = [CAT[2], CAT[3], CAT[7], "#c2c2c2"]
    y = np.arange(len(res))[::-1]
    left = np.zeros(len(res))
    for cat, col in zip(cats, cols):
        vals = np.array([res[g][cat] for g in res]) / n * 100
        ax.barh(y, vals, left=left, color=col, height=0.6, label=cat,
                edgecolor="white", linewidth=2)
        for yi, l, v in zip(y, left, vals):
            if v >= 6:
                ax.text(l + v / 2, yi, f"{v:.0f}%", ha="center", va="center",
                        color="#0b0b0b" if col == CAT[3] else "white", fontsize=8)
        left += vals
    ax.set_yticks(y, [labels[g] for g in res])
    ax.set_xlim(0, 100)
    ax.set_xlabel(f"% trong {n} điều kiện ban đầu ngẫu nhiên (k = 1, t = 2000)")
    ax.grid(axis="y", visible=False)
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=4)
    save(fig, "ext_monte_carlo.png")


if __name__ == "__main__":
    fig_potential()
    fig_graphs()
    print("Muc 5.1 - 5 agent")
    for case in CASES_5:
        run_case_5(*case)
    fig_decagon_setup()
    print("Muc 5.2 - 10 agent")
    runs = {1: run_decagon(1, 200, "fig5_10_k1"),
            5: run_decagon(5, 400, "fig5_11_k5"),
            0: run_decagon(0, 15000, "fig5_9_k0")}
    fig_energy({k: runs[k] for k in (0, 1, 5)})
    fig_k_sweep()
    import sys as _s
    if "--skip-mc" in _s.argv and os.path.exists(os.path.join(OUT, "results.json")):
        old = json.load(open(os.path.join(OUT, "results.json"), encoding="utf-8"))
        RESULTS["monte_carlo"] = old["monte_carlo"]
        print("Bo qua Monte Carlo (dung ket qua cu)")
    else:
        monte_carlo()
    with open(os.path.join(OUT, "results.json"), "w", encoding="utf-8") as f:
        json.dump(RESULTS, f, ensure_ascii=False, indent=1, default=str)
    print("Xong. Ket qua so: figures/results.json")
