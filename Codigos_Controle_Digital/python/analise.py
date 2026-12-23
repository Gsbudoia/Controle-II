import json
from pathlib import Path
import control as ct
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import least_squares

RAIZ = Path(__file__).resolve().parent.parent
FIG = RAIZ / "figuras"
FIG.mkdir(exist_ok=True)
TS, PPR, UMIN, UMAX = 0.02, 2, 0.6, 1.0     # 2 fendas no disco

def ler(nome):
    d = np.loadtxt(RAIZ / "dados" / nome, delimiter=",", skiprows=1)
    return d[:, 1] / PPR, d[:, 2] / PPR, d[:, 3]      # r, y em rot/s; u

# ---------- 1. identificacao: y[k+1] = a y[k] + b u[k-d] + c ----------
ensaios = [ler(f"ensaio{i}.csv") for i in (1, 2, 3)]

def simular_ma(p, y, u, d, k0=100):
    a, b, c = p
    ym = y.copy()
    for k in range(k0, len(y) - 1):
        ym[k + 1] = a * ym[k] + b * u[k - d] + c
    return ym[k0:]

def ajustar(d):
    res = lambda p: np.concatenate([simular_ma(p, y, u, d) - y[100:] for _, y, u in ensaios[:2]])
    return least_squares(res, [0.8, 4, 2], bounds=([0, 0, -100], [0.999, 100, 100]))

custos = {d: ajustar(d) for d in range(6)}
d = min(custos, key=lambda i: custos[i].cost)
a, b, c = custos[d].x

def indices(y, ym):
    e = y - ym
    return float(np.sqrt(np.mean(e**2))), float(100 * (1 - np.linalg.norm(e) / np.linalg.norm(y - y.mean())))

ajuste = [indices(y[100:], simular_ma((a, b, c), y, u, d)) for _, y, u in ensaios]

# ---------- 2. projeto do PI discreto ----------
z = ct.tf([1, 0], [1], TS)
Gp = ct.tf([b], np.r_[1, -a, np.zeros(d)], TS)
P_DES = np.exp(-TS / 0.2)                  # polo desejado (tau = 0,2 s)
Kc = (1 - P_DES) / b
D = Kc * (z - a) / (z - 1)                 # zero cancela o polo da planta
T = ct.minreal(ct.feedback(D * Gp, 1), verbose=False)
polos = ct.poles(T)
resp = ct.step_response(T, np.arange(0, 2.0 + TS / 2, TS))
info = ct.step_info(T, T=np.arange(0, 2.0 + TS / 2, TS), SettlingTimeThreshold=0.02)
# valores efetivamente gravados (erro em pulsos/s), convertidos para rot/s
KP, KI = 0.00374 * PPR, 0.00282 * PPR

# ---------- 3. malha fechada: simulado x medido ----------
rm, ym, um = ler("malha_fechada.csv")
N = len(rm)
t = np.arange(N) * TS
ys, us = np.zeros(N), np.zeros(N)
I, y = 0.8, 0.0
hist = [0.0] * (d + 1)
for k in range(N):
    ys[k] = y
    if rm[k] > 0:
        e = rm[k] - y
        v = I + (KP + KI) * e
        us[k] = min(max(v, UMIN), UMAX)
        if v == us[k]:
            I += KI * e
    hist.append(us[k])
    u_at = hist[-1 - d]
    y = a * y + b * u_at + c if u_at > 0 else 0.0

def metricas(y, ini, fim, rant):
    s, r = y[ini:fim], rm[ini]
    m = np.convolve(s, np.ones(5) / 5, "valid")    # filtra pulsos isolados
    pico = max(0.0, m.max() - r) if r > rant else max(0.0, r - m.min())
    fora = np.where(np.abs(m - r) > 0.02 * r)[0]
    return dict(mp=float(100 * pico / abs(r - rant)),
                ts=float((fora.max() + 3) * TS) if len(fora) else 0.0,
                ess=float(r - s[-50:].mean()))

trechos = {"0 -> 23,5": (50, 220, 0), "23,5 -> 25,5": (250, 428, 23.5),
           "25,5 -> 23,5": (450, 575, 25.5)}
tab = {n: dict(sim=metricas(ys, *v), med=metricas(ym, *v)) for n, v in trechos.items()}
# RMSE sem os intervalos das perturbacoes
livre = np.r_[100:220, 275:428, 475:575]
rmse_mf = float(np.sqrt(np.mean((ym[livre] - ys[livre])**2)))

# perturbacoes manuais: inicio (amostra) e fim da janela de analise
pert = []
for ini, fim in ((220, 250), (428, 450), (661, 761)):
    r = rm[ini]
    s = ym[ini:fim]
    kmin = int(s.argmin())
    m = np.convolve(ym[ini:fim + 4], np.ones(5) / 5, "valid")
    fora = np.where(np.abs(m - r) > 0.02 * r)[0]
    rec = float((fora.max() + 3) * TS) if ini != 428 else None   # P2: referencia muda em seguida
    pert.append(dict(t=ini * TS, r=float(r), ymin=float(s.min()), queda=float(100 * (r - s.min()) / r),
                     pico=float(s[kmin:].max()), umax=float(um[ini:fim].max()), rec=rec))

# margens de estabilidade e lugar das raizes
malha = D * Gp
gm, pm, wcg, wcp = ct.margin(malha)
ganhos = np.linspace(0, 1.2, 600)
lr = ct.root_locus_map(ct.tf([1], [1, -1, 0], TS), gains=ganhos)

# ---------- 4. figuras ----------
def salvar(nome):
    plt.tight_layout()
    plt.savefig(FIG / nome, dpi=160)
    plt.close()

_, y3, u3 = ensaios[2]
fig, (x1, x2) = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
tt = np.arange(len(y3)) * TS
x1.plot(tt, y3, label="medido (ensaio 3)")
x1.plot(tt[100:], simular_ma((a, b, c), y3, u3, d), label="modelo")
x1.set_ylabel("y [rot/s]"); x1.legend(); x1.grid(alpha=.3)
x2.step(tt, u3, where="post"); x2.set_ylabel("u [duty]"); x2.set_xlabel("t [s]"); x2.grid(alpha=.3)
salvar("identificacao.png")

plt.figure(figsize=(5, 5))
ang = np.linspace(0, 2 * np.pi, 300)
plt.plot(np.cos(ang), np.sin(ang), "k--", lw=1)
plt.plot(polos.real, polos.imag, "x", ms=10, mew=2, label="polos de malha fechada")
plt.plot([a], [0], "o", mfc="none", ms=9, label="zero de D(z) / polo da planta")
plt.plot([1], [0], "s", mfc="none", ms=9, label="polo do integrador")
plt.axis("equal"); plt.ylim(-1.2, 1.6); plt.grid(alpha=.3); plt.legend(loc="upper left", fontsize=8)
plt.xlabel("Re(z)"); plt.ylabel("Im(z)")
salvar("polos.png")

plt.figure(figsize=(8, 3.5))
plt.step(resp.time, resp.outputs, where="post")
plt.axhline(1, color="k", ls="--", lw=1)
plt.xlabel("t [s]"); plt.ylabel("y/r (modelo linear)"); plt.grid(alpha=.3)
salvar("degrau_projeto.png")

fig, (x1, x2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
x1.plot(t, rm, "k--", label="r[k]"); x1.plot(t, ym, label="y medido"); x1.plot(t, ys, label="y simulado")
x1.set_ylabel("rot/s"); x1.legend(loc="lower right"); x1.grid(alpha=.3)
x2.step(t, um, where="post", label="u medido"); x2.step(t, us, where="post", label="u simulado")
x2.axhline(UMAX, color="r", ls=":", lw=1); x2.axhline(UMIN, color="r", ls=":", lw=1)
x2.set_ylabel("duty"); x2.set_xlabel("t [s]"); x2.legend(loc="lower right"); x2.grid(alpha=.3)
salvar("sim_x_medido.png")

fig, (x1, x2) = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
x1.plot(t[150:], rm[150:], "k--", label="r[k]"); x1.plot(t[150:], ym[150:], label="y medido")
for n_, q in enumerate(pert, 1):
    x1.annotate(f"P{n_}", (q["t"] + 0.1, q["ymin"]), fontsize=10)
x1.set_ylabel("rot/s"); x1.legend(loc="lower right"); x1.grid(alpha=.3)
x2.step(t[150:], um[150:], where="post"); x2.axhline(UMAX, color="r", ls=":", lw=1)
x2.set_ylabel("duty"); x2.set_xlabel("t [s]"); x2.grid(alpha=.3)
salvar("perturbacao.png")

plt.figure(figsize=(5, 5))
plt.plot(np.cos(ang), np.sin(ang), "k--", lw=1)
loc = np.asarray(lr.loci)
for col in range(loc.shape[1]):
    plt.plot(loc[:, col].real, loc[:, col].imag, ".", ms=2, color="C0")
plt.plot([0, 1], [0, 0], "x", color="k", ms=9, label="polos de malha aberta")
plt.plot(polos.real, polos.imag, "s", color="C3", label="ganho adotado")
plt.axis("square"); plt.xlim(-1.3, 1.3); plt.ylim(-1.3, 1.3); plt.grid(alpha=.3); plt.legend(loc="upper left", fontsize=8)
plt.xlabel("Re(z)"); plt.ylabel("Im(z)")
salvar("lugar_raizes.png")

plt.figure(figsize=(8, 3.4))
for (x, nome, alt) in ((0.5, "ESP32", 3.0), (6.5, "PICDEM Mechatronics", 3.0)):
    plt.gca().add_patch(plt.Rectangle((x, 0), 3, alt, fill=False, lw=1.5))
    plt.text(x + 1.5, alt + 0.15, nome, ha="center", weight="bold")
for yy, e, dr, txt in ((2.5, "GPIO25", "J1: P1", "lado alto"), (1.8, "GPIO26", "J1: N2", "PWM 500 Hz"),
                       (1.1, "GPIO27", "J7", "divisor resistivo"), (0.4, "GND", "GND", "")):
    plt.plot([3.5, 6.5], [yy, yy], "k", lw=1)
    plt.text(3.4, yy, e, ha="right", va="center"); plt.text(6.6, yy, dr, ha="left", va="center")
    plt.text(5, yy + 0.08, txt, ha="center", fontsize=8)
    if e != "GND":
        xa, xb = (6.1, 6.4) if e != "GPIO27" else (3.9, 3.6)
        plt.annotate("", (xb, yy), (xa, yy), arrowprops=dict(arrowstyle="->"))
plt.text(2.0, -0.35, "USB -> PC (Python)", ha="center", fontsize=9)
plt.text(8.0, -0.35, "DRIVE1/DRIVE2 -> motor CC", ha="center", fontsize=9)
plt.xlim(0, 10); plt.ylim(-0.6, 3.5); plt.axis("off")
salvar("ligacoes.png")

res = dict(a=a, b=b, c=c, d=d, K=b / (1 - a), tau=-TS / np.log(a), ajuste=ajuste, Kc=Kc, Kc_grav=KP + KI,
           p_des=float(P_DES), polos=[float(p.real) for p in polos], polos_im=[float(p.imag) for p in polos],
           mp_lin=float(info["Overshoot"]), ts_lin=float(info["SettlingTime"]), tab=tab, rmse_mf=rmse_mf, pert=pert,
           pm=float(pm), gm_db=float(20 * np.log10(gm)), wcp=float(wcp))
(FIG / "resultados.json").write_text(json.dumps(res, indent=2))
print("Gp(z) =", Gp, "\nD(z) =", D, "\nT(z) =", T)
print(json.dumps(res, indent=2))
