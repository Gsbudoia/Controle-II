import csv, sys, time
import matplotlib.pyplot as plt
import serial

TS = 0.02
porta = sys.argv[1]
t, y, u, r = [], [], [], []

plt.ion()
fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True)
ly, = ax1.plot([], [], label="y")
lr, = ax1.plot([], [], "--", label="r")
ax1.legend()
lu, = ax2.step([], [], where="post")
ax1.set_ylabel("y [pulsos/s]")
ax2.set_ylabel("u [duty]")
for lim, nome in ((1.0, "saturação máx. (1,0)"), (0.6, "saturação mín. (0,6)")):
    ax2.axhline(lim, color="r", ls=":", lw=1, label=nome)
ax2.legend(loc="lower right")
ax2.set_xlabel("t [s]")

with serial.Serial(porta, 115200, timeout=1) as s, open("malha_fechada.csv", "w", newline="") as f:
    time.sleep(2)  # a ESP32 reinicia ao abrir a porta
    s.reset_input_buffer()
    w = csv.writer(f)
    w.writerow(["k", "r", "y", "u"])
    s.write(b"g")
    try:
        while True:
            linha = s.readline().decode(errors="ignore").strip()
            if linha == "FIM" or not linha:
                break
            p = linha.split(",")
            if len(p) != 4:
                continue
            w.writerow(p)
            t.append(int(p[0]) * TS)
            r.append(float(p[1]))
            y.append(float(p[2]))
            u.append(float(p[3]))
            if len(t) % 10 == 0:
                ly.set_data(t, y)
                lr.set_data(t, r)
                lu.set_data(t, u)
                for ax in (ax1, ax2):
                    ax.relim()
                    ax.autoscale_view()
                plt.pause(0.001)
    finally:
        s.write(b"s")

ly.set_data(t, y)
lr.set_data(t, r)
lu.set_data(t, u)
for ax in (ax1, ax2):
    ax.relim()
    ax.autoscale_view()
fig.savefig("malha_fechada.png", dpi=150)
print(f"{len(t)} amostras salvas em malha_fechada.csv")
plt.ioff()
plt.show()
