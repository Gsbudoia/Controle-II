import csv, sys, time
import matplotlib.pyplot as plt
import serial

TS = 0.02
porta = sys.argv[1]
t, y, u = [], [], []

plt.ion()
fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True)
ly, = ax1.plot([], [])
lu, = ax2.step([], [], where="post")
ax1.set_ylabel("y [rev/s]")
ax2.set_ylabel("u [duty]")
ax2.set_xlabel("t [s]")

with serial.Serial(porta, 115200, timeout=1) as s, open("ensaio.csv", "w", newline="") as f:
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
            y.append(float(p[2]))
            u.append(float(p[3]))
            if len(t) % 10 == 0:
                ly.set_data(t, y)
                lu.set_data(t, u)
                for ax in (ax1, ax2):
                    ax.relim()
                    ax.autoscale_view()
                plt.pause(0.001)
    finally:
        s.write(b"s")

ly.set_data(t, y)
lu.set_data(t, u)
for ax in (ax1, ax2):
    ax.relim()
    ax.autoscale_view()
fig.savefig("ensaio.png", dpi=150)
print(f"{len(t)} amostras salvas em ensaio.csv")
plt.ioff()
plt.show()
