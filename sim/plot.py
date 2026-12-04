"""Plot simulator runs: python3 plot.py [scenario ...]  (default: all CSVs in out/)."""
import csv, glob, os, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

STATE_COL = {0: "#bbbbbb", 1: "#dfe7ee", 2: "#2f7fd6", 3: "#f08a24", 4: "#30b3a5", 5: "#9a5cc6", -1: "#222222"}
STATE_NAME = {0: "startup", 1: "idle", 2: "cool", 3: "defrost", 4: "drip", 5: "test", -1: "power out"}

def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: [float(r[k]) if r[k] not in ("nan", "") else float("nan") for r in rows] for k in rows[0]}

def plot(name, window=None):
    d = load(f"out/{name}.csv")
    t = d["t_h"]
    idx = [i for i, x in enumerate(t) if window is None or window[0] <= x <= window[1]]
    sel = lambda k: [d[k][i] for i in idx]
    tt = sel("t_h")
    fig, ax = plt.subplots(3, 1, figsize=(11, 6.5), sharex=True,
                           gridspec_kw={"height_ratios": [3, 1.3, 0.5]})
    ax[0].plot(tt, sel("cab_true"), color="#1b4f8a", lw=1.4, label="cabinet (actual)")
    ax[0].plot(tt, sel("cab_read"), color="#1b4f8a", lw=0.6, alpha=0.5, ls="--", label="cabinet (sensor)")
    ax[0].plot(tt, sel("evap_true"), color="#d1495b", lw=0.9, label="evaporator coil")
    ax[0].set_ylabel("°F")
    ax[0].axhline(0, color="#888", lw=0.5)
    ax2 = ax[0].twinx()
    ax2.plot(tt, sel("frost"), color="#7aa6c2", lw=1, alpha=0.7)
    ax2.set_ylabel("frost load", color="#7aa6c2")
    ax[0].legend(loc="upper left", fontsize=8, ncol=3)
    ax[1].plot(tt, sel("amps"), color="#444", lw=0.7)
    ax[1].set_ylabel("amps")
    st = sel("state")
    for i in range(len(tt) - 1):
        ax[2].axvspan(tt[i], tt[i + 1], color=STATE_COL.get(int(st[i]), "#fff"), lw=0)
    ax[2].set_yticks([])
    ax[2].set_xlabel("hours")
    handles = [plt.Rectangle((0, 0), 1, 1, color=STATE_COL[k]) for k in (2, 1, 3, 4, -1)]
    ax[2].legend(handles, [STATE_NAME[k] for k in (2, 1, 3, 4, -1)], loc="upper center",
                 bbox_to_anchor=(0.5, -0.9), ncol=5, fontsize=8, frameon=False)
    fig.suptitle(name.replace("_", " "), fontsize=12)
    fig.tight_layout()
    os.makedirs("out/png", exist_ok=True)
    suffix = "" if window is None else f"_{int(window[0])}-{int(window[1])}h"
    fig.savefig(f"out/png/{name}{suffix}.png", dpi=110)
    plt.close(fig)

if __name__ == "__main__":
    names = sys.argv[1:] or [os.path.basename(p)[:-4] for p in glob.glob("out/*.csv") if "trace" not in p]
    for n in names:
        plot(n)
    if not sys.argv[1:]:
        plot("normal", (20, 32))
        plot("cab_sensor_fail", (160, 190))
        plot("comp_stall", (23, 28))
        plot("power_outage", (18, 30))
    print("plots in out/png")
