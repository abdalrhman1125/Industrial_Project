"""Desktop GUI for the ESP32 BLE ranging experiment (Pluto B as receiver).

    py esp32_ble/ble_gui.py

What it does (same method and same files as ble_rx.py / ble_fit.py):
  * Measure    - one calibration/test point: packets, power, SNR, clipping,
                 estimated distance. Appends a row to ble_calibration_log.csv.
  * Fit model  - fits P(d) = P0 - 10 n log10(d / 1 m) to the label=on valid rows,
                 saves ble_pathloss_model.json.
  * 3-position estimate - linear average of the last 3 test/blind rows
                 (move the ESP32 +/-5 cm between them) -> distance.
  * Live       - continuous distance estimate (smoothed over the last 5 updates).
  * Plot       - path-loss chart (hover a point for its values), log table,
                 delete a bad row.

Do not run ble_rx.py at the same time: only one program can use Pluto B.
"""
import collections
import csv
import gc
import json
import os
import queue
import threading
import time
from datetime import datetime
import tkinter as tk
from tkinter import ttk, messagebox

import numpy as np
import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

import adi
import ble_rx as b

LOG = b.LOG_PATH
MODEL = b.MODEL_PATH
D0 = 1.0
HEADER = ["timestamp", "label", "distance_m", "tx_power", "rx_gain_db", "threshold_db",
          "captures", "packets", "rejected", "power_dbfs", "power_std_db", "snr_db",
          "noise_dbfs", "max_abs", "valid"]
TX_POWER = "0dBm"          # fixed in esp32_tx.ino
LIVE_CAPTURES = 10         # 0.65 s of signal per live update
LIVE_MIN_PACKETS = 10
LIVE_SMOOTH = 5

# chart colours (same reference palette as receiver/dashboard.html)
C_CAL = "#257de0"
C_TEST = "#f47230"
C_LIVE = "#00b894"
C_FIT = "#3d3d3d"
C_BAND = "#e3e3e3"
C_GRID = "#ececec"
C_TEXT = "#333333"
C_MUTED = "#777777"
C_OK = "#1f8a4c"
C_BAD = "#c0392b"


# ---------------------------------------------------------------- data files
def read_log():
    if not os.path.exists(LOG):
        return []
    with open(LOG, newline="", encoding="utf-8-sig") as fh:
        return list(csv.DictReader(fh))


def write_log(rows):
    with open(LOG, "w", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=HEADER)
        wr.writeheader()
        wr.writerows(rows)


def append_log(row):
    new = not os.path.exists(LOG)
    with open(LOG, "a", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=HEADER)
        if new:
            wr.writeheader()
        wr.writerow(row)


def read_model():
    if not os.path.exists(MODEL):
        return None
    with open(MODEL) as fh:
        return json.load(fh)


def distance_from(power_dbfs, model):
    return model["d0_m"] * 10 ** ((model["p0_dbfs"] - power_dbfs) / (10 * model["n"]))


def fit_model(rows):
    rows = [r for r in rows if r["label"] == "on" and r["distance_m"] and r["valid"] == "True"]
    if len(rows) < 3:
        raise ValueError(f"Need at least 3 valid calibration (label=on) rows, have {len(rows)}.")
    setups = {(r["tx_power"], r["rx_gain_db"], r["threshold_db"]) for r in rows}
    if len(setups) > 1:
        raise ValueError(f"Rows use different TX power / RX gain / threshold:\n{setups}")
    d = np.array([float(r["distance_m"]) for r in rows])
    p = np.array([float(r["power_dbfs"]) for r in rows])
    x = -10 * np.log10(d / D0)
    (p0, n), *_ = np.linalg.lstsq(np.c_[np.ones_like(x), x], p, rcond=None)
    resid = p - (p0 + n * x)
    sigma = float(np.sqrt(np.sum(resid ** 2) / max(len(p) - 2, 1)))
    tx, rxg, th = next(iter(setups))
    return {"p0_dbfs": round(float(p0), 3), "n": round(float(n), 4), "d0_m": D0,
            "sigma_db": round(sigma, 3), "tx_power": tx, "rx_gain_db": float(rxg),
            "threshold_db": float(th), "points": len(rows),
            "d_min_m": float(d.min()), "d_max_m": float(d.max())}


# ---------------------------------------------------------------- receiver
class Receiver:
    """Owns Pluto B. Used only from the worker thread."""

    def __init__(self):
        self.rx = None
        self.uri = None
        self.gain = None

    def connect(self, gain):
        if self.rx is not None and self.gain == gain:
            return
        self.close()
        uri = b.find_usb_uri(b.PLUTO_B_SERIAL)
        rx = adi.Pluto(uri=uri)
        rx.sample_rate = b.FS
        rx.rx_lo = b.FC
        rx.rx_rf_bandwidth = b.RX_BW
        rx.rx_buffer_size = b.RX_BUF
        rx.gain_control_mode_chan0 = "manual"
        rx.rx_hardwaregain_chan0 = gain
        rx._rxadc.set_kernel_buffers_count(1)
        self.rx, self.uri, self.gain = rx, uri, gain

    def capture(self, n, threshold, flush=True):
        if flush:
            for _ in range(b.FLUSH_READS):
                self.rx.rx()
        packets, noises, rejected = [], [], 0
        for _ in range(n):
            pk, noise, _pw, _runs, rej = b.detect_packets(self.rx.rx(), threshold)
            packets += pk
            noises.append(noise)
            rejected += rej
        return packets, noises, rejected

    def close(self):
        if self.rx is not None:
            try:
                self.rx.rx_destroy_buffer()
            except Exception:
                pass
            self.rx = None
            gc.collect()


def summarize(packets, noises, min_packets):
    s = {"packets": len(packets),
         "noise_dbfs": 10 * np.log10(np.median(noises) / b.ADC_FS ** 2) if noises else float("nan")}
    if packets:
        p = np.array([q["p"] for q in packets])
        s["power_dbfs"] = 10 * np.log10(np.mean(p) / b.ADC_FS ** 2)
        s["std_db"] = float(np.std(10 * np.log10(p / b.ADC_FS ** 2)))
        s["snr_db"] = float(np.mean([q["snr_db"] for q in packets]))
        s["max_abs"] = max(q["max_abs"] for q in packets)
    else:
        s.update(power_dbfs=float("nan"), std_db=float("nan"), snr_db=float("nan"), max_abs=0.0)
    s["clipping"] = s["max_abs"] > 0.9 * b.ADC_FS
    s["valid"] = s["packets"] >= min_packets and not s["clipping"]
    return s


# ---------------------------------------------------------------- GUI
class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Cognitive V2X - ESP32 BLE ranging")
        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        self.geometry(f"{min(1360, sw - 40)}x{min(860, sh - 90)}+10+10")
        self.minsize(1000, 640)
        try:
            self.state("zoomed")
        except tk.TclError:
            pass
        self.q = queue.Queue()
        self.rxr = Receiver()
        self.busy = False
        self.live_on = False
        self.live_est = None
        self.hover_pts = []

        style = ttk.Style(self)
        if "vista" in style.theme_names():
            style.theme_use("vista")
        style.configure("Big.TLabel", font=("Segoe UI", 28, "bold"))
        style.configure("Head.TLabel", font=("Segoe UI", 11, "bold"))
        style.configure("Val.TLabel", font=("Consolas", 10))

        self._build()
        self.refresh()
        self.after(100, self._poll)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    # ---------- layout
    def _build(self):
        left = ttk.Frame(self, padding=10)
        left.pack(side="left", fill="y")
        right = ttk.Frame(self, padding=(0, 10, 10, 10))
        right.pack(side="left", fill="both", expand=True)

        # settings
        st = ttk.LabelFrame(left, text="Settings (keep fixed for a calibration)", padding=8)
        st.pack(fill="x")
        self.v_gain = tk.DoubleVar(value=50)
        self.v_thr = tk.DoubleVar(value=10)
        self.v_caps = tk.IntVar(value=15)
        self.v_rep = tk.IntVar(value=3)
        for i, (txt, var, lo, hi) in enumerate([
                ("RX gain dB", self.v_gain, 0, 70),
                ("Threshold dB", self.v_thr, 4, 20),
                ("Captures", self.v_caps, 5, 40),
                ("Batches", self.v_rep, 1, 6)]):
            r, c = divmod(i, 2)
            ttk.Label(st, text=txt).grid(row=r, column=2 * c, sticky="w", pady=2, padx=(0 if c == 0 else 10, 4))
            ttk.Spinbox(st, textvariable=var, from_=lo, to=hi, increment=1, width=5).grid(
                row=r, column=2 * c + 1, sticky="e", pady=2)

        # measure
        ms = ttk.LabelFrame(left, text="Measure one point", padding=8)
        ms.pack(fill="x", pady=(10, 0))
        ttk.Label(ms, text="Distance (m)").grid(row=0, column=0, sticky="w")
        self.v_dist = tk.StringVar()
        ttk.Entry(ms, textvariable=self.v_dist, width=9).grid(row=0, column=1, sticky="e")
        ttk.Label(ms, text="Label").grid(row=1, column=0, sticky="w", pady=4)
        self.v_label = tk.StringVar(value="on")
        ttk.Combobox(ms, textvariable=self.v_label, values=["on", "test", "blind", "check"],
                     width=7, state="readonly").grid(row=1, column=1, sticky="e", pady=4)
        ttk.Label(ms, text="on = calibration, test/blind = estimate only,\nblind: leave distance empty",
                  foreground=C_MUTED).grid(row=2, column=0, columnspan=2, sticky="w")
        self.b_measure = ttk.Button(ms, text="Measure", command=self.on_measure)
        self.b_measure.grid(row=3, column=0, columnspan=2, sticky="ew", pady=(8, 0))
        ms.columnconfigure(0, weight=1)

        self.v_status = tk.StringVar(value="Idle")
        ttk.Label(left, textvariable=self.v_status, foreground=C_MUTED, wraplength=320).pack(
            fill="x", pady=(6, 0))

        # last result
        rs = ttk.LabelFrame(left, text="Last measurement", padding=8)
        rs.pack(fill="x", pady=(8, 0))
        self.res_vars = {}
        for i, key in enumerate(["Packets", "Power", "SNR", "Spread", "Max |x|", "Valid", "Estimate"]):
            r, c = divmod(i, 2)
            span = 3 if key == "Estimate" else 1
            ttk.Label(rs, text=key, foreground=C_MUTED).grid(row=r, column=2 * c, sticky="w",
                                                             padx=(0 if c == 0 else 10, 4))
            v = tk.StringVar(value="-")
            lab = ttk.Label(rs, textvariable=v, style="Val.TLabel")
            lab.grid(row=r, column=2 * c + 1, columnspan=span, sticky="w")
            self.res_vars[key] = (v, lab)

        # model
        md = ttk.LabelFrame(left, text="Path-loss model", padding=8)
        md.pack(fill="x", pady=(8, 0))
        self.v_model = tk.StringVar(value="no model yet")
        ttk.Label(md, textvariable=self.v_model, style="Val.TLabel", justify="left").pack(anchor="w")
        bf = ttk.Frame(md)
        bf.pack(fill="x", pady=(6, 0))
        ttk.Button(bf, text="Fit model", command=self.on_fit).pack(side="left", expand=True, fill="x")
        ttk.Button(bf, text="3-position estimate", command=self.on_three).pack(
            side="left", expand=True, fill="x", padx=(6, 0))

        # live
        lv = ttk.LabelFrame(left, text="Live distance", padding=8)
        lv.pack(fill="x", pady=(8, 0))
        self.v_live = tk.StringVar(value="--.-- m")
        ttk.Label(lv, textvariable=self.v_live, style="Big.TLabel", foreground=C_TEXT).pack()
        self.v_live_info = tk.StringVar(value="needs a fitted model")
        ttk.Label(lv, textvariable=self.v_live_info, foreground=C_MUTED).pack()
        self.b_live = ttk.Button(lv, text="Start live", command=self.on_live)
        self.b_live.pack(fill="x", pady=(6, 0))

        # chart
        self.fig = Figure(figsize=(8, 4.6), dpi=100)
        self.fig.subplots_adjust(left=0.08, right=0.98, top=0.92, bottom=0.12)
        self.ax = self.fig.add_subplot(111)
        self.canvas = FigureCanvasTkAgg(self.fig, master=right)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self.canvas.mpl_connect("motion_notify_event", self._hover)

        # table
        tb = ttk.Frame(right)
        tb.pack(fill="x", pady=(8, 0))
        cols = ["time", "label", "dist", "packets", "power", "spread", "snr", "valid"]
        heads = ["Time", "Label", "Distance m", "Packets", "Power dBFS", "Spread dB", "SNR dB", "Valid"]
        self.tree = ttk.Treeview(tb, columns=cols, show="headings", height=7)
        for c, h in zip(cols, heads):
            self.tree.heading(c, text=h)
            self.tree.column(c, width=150 if c == "time" else 95, anchor="center")
        sb = ttk.Scrollbar(tb, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=sb.set)
        self.tree.pack(side="left", fill="x", expand=True)
        sb.pack(side="left", fill="y")
        self.tree.tag_configure("bad", foreground=C_BAD)
        tbb = ttk.Frame(right)
        tbb.pack(fill="x", pady=(4, 0))
        ttk.Button(tbb, text="Delete selected row", command=self.on_delete).pack(side="left")
        ttk.Button(tbb, text="Refresh", command=self.refresh).pack(side="left", padx=6)
        ttk.Label(tbb, text=f"Log: {LOG}", foreground=C_MUTED).pack(side="right")

    # ---------- table + chart
    def refresh(self):
        self.rows = read_log()
        self.model = read_model()
        self.tree.delete(*self.tree.get_children())
        for i, r in enumerate(self.rows):
            vals = [r["timestamp"].replace("T", " "), r["label"], r["distance_m"] or "-",
                    r["packets"], r["power_dbfs"], r["power_std_db"], r["snr_db"], r["valid"]]
            self.tree.insert("", "end", iid=str(i), values=vals,
                             tags=() if r["valid"] == "True" else ("bad",))
        if self.rows:
            self.tree.see(str(len(self.rows) - 1))
        m = self.model
        if m:
            acc = 100 * (10 ** (m["sigma_db"] / (10 * m["n"])) - 1)
            self.v_model.set(f"P0 (1 m) {m['p0_dbfs']:8.2f} dBFS\n"
                             f"n        {m['n']:8.2f}  (free space 2)\n"
                             f"sigma    {m['sigma_db']:8.2f} dB  (~ +/-{acc:.0f}% dist)\n"
                             f"range    {m['d_min_m']:.2f} - {m['d_max_m']:.2f} m, {m['points']} pts\n"
                             f"RX gain  {m['rx_gain_db']:g} dB, thr {m['threshold_db']:g} dB")
        else:
            self.v_model.set("no model yet - measure label=on\npoints, then press Fit model")
        self.draw()

    def draw(self):
        ax = self.ax
        ax.clear()
        self.hover_pts = []
        ax.set_xscale("log")
        ax.set_facecolor("white")
        ax.grid(True, which="both", color=C_GRID, lw=0.8)
        ax.set_axisbelow(True)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        for s in ("left", "bottom"):
            ax.spines[s].set_color("#bbbbbb")
        ax.tick_params(colors=C_MUTED, labelsize=9)
        ax.set_xlabel("Distance (m, log scale)", color=C_TEXT)
        ax.set_ylabel("Packet power (dBFS)", color=C_TEXT)
        ax.set_title("ESP32 BLE path loss  P(d) = P0 - 10 n log10(d)", color=C_TEXT,
                     fontsize=11, loc="left")

        cal = [r for r in self.rows if r["label"] == "on" and r["distance_m"]]
        tst = [r for r in self.rows if r["label"] in ("test", "blind") and r["distance_m"]]
        xs = []

        m = self.model
        if m:
            lo = min([m["d_min_m"]] + [float(r["distance_m"]) for r in self.rows if r["distance_m"]]) * 0.8
            hi = max([m["d_max_m"]] + [float(r["distance_m"]) for r in self.rows if r["distance_m"]]) * 1.25
            dd = np.geomspace(lo, hi, 120)
            pp = m["p0_dbfs"] - 10 * m["n"] * np.log10(dd / m["d0_m"])
            ax.fill_between(dd, pp - m["sigma_db"], pp + m["sigma_db"], color=C_BAND, lw=0,
                            label=f"model +/- sigma ({m['sigma_db']:.1f} dB)")
            ax.plot(dd, pp, color=C_FIT, lw=2, label=f"fit  n = {m['n']:.2f}")

        def scatter(rows, color, marker, name):
            ok = [r for r in rows if r["valid"] == "True" and r["power_dbfs"] not in ("", "nan")]
            bad = [r for r in rows if r["valid"] != "True" and r["power_dbfs"] not in ("", "nan")]
            for group, filled in ((ok, True), (bad, False)):
                if not group:
                    continue
                d = [float(r["distance_m"]) for r in group]
                p = [float(r["power_dbfs"]) for r in group]
                xs.extend(d)
                ax.scatter(d, p, s=64, marker=marker, zorder=3, linewidths=2,
                           facecolors=color if filled else "white", edgecolors="white" if filled else color,
                           label=name if filled else f"{name} (not valid)")
                for r, di, pi in zip(group, d, p):
                    self.hover_pts.append((di, pi, f"{r['label']}  {di:.2f} m\n{pi:.2f} dBFS\n"
                                                  f"{r['packets']} packets, spread {r['power_std_db']} dB"))

        scatter(cal, C_CAL, "o", "calibration")
        scatter(tst, C_TEST, "D", "test (true distance)")

        if self.live_est is not None:
            ax.axvline(self.live_est, color=C_LIVE, lw=2, ls="--", label=f"live {self.live_est:.2f} m")

        if not cal and not tst and not m:
            ax.text(0.5, 0.5, "No measurements yet.\nSet distance + label 'on', then press Measure.",
                    transform=ax.transAxes, ha="center", va="center", color=C_MUTED)
            ax.set_xlim(0.5, 5)
        elif xs or m:
            span = xs + ([m["d_min_m"], m["d_max_m"]] if m else [])
            if self.live_est is not None:
                span.append(self.live_est)
            lo, hi = min(span) * 0.8, max(span) * 1.25
            ticks = [t for t in (0.25, 0.5, 0.75, 1, 1.5, 2, 3, 4, 5, 7, 10, 15, 20, 30, 50)
                     if lo <= t <= hi]
            ax.set_xticks(ticks)
            ax.set_xticklabels([f"{t:g}" for t in ticks])
            ax.minorticks_off()
            ax.set_xlim(lo, hi)
        if cal or tst or m:
            ax.legend(loc="upper right", fontsize=9, frameon=False)
        self.annot = ax.annotate("", xy=(0, 0), xytext=(12, 12), textcoords="offset points",
                                 fontsize=9, color=C_TEXT,
                                 bbox=dict(boxstyle="round,pad=0.4", fc="white", ec="#bbbbbb"))
        self.annot.set_visible(False)
        self.canvas.draw_idle()

    def _hover(self, ev):
        if ev.inaxes is not self.ax or not self.hover_pts:
            if self.annot.get_visible():
                self.annot.set_visible(False)
                self.canvas.draw_idle()
            return
        pts = np.array([[x, y] for x, y, _ in self.hover_pts])
        disp = self.ax.transData.transform(pts)
        dist = np.hypot(disp[:, 0] - ev.x, disp[:, 1] - ev.y)
        i = int(np.argmin(dist))
        if dist[i] < 12:
            self.annot.xy = (pts[i, 0], pts[i, 1])
            self.annot.set_text(self.hover_pts[i][2])
            self.annot.set_visible(True)
            self.canvas.draw_idle()
        elif self.annot.get_visible():
            self.annot.set_visible(False)
            self.canvas.draw_idle()

    # ---------- actions
    def _settings(self):
        try:
            return (float(self.v_gain.get()), float(self.v_thr.get()),
                    int(self.v_caps.get()), int(self.v_rep.get()))
        except (tk.TclError, ValueError):
            raise ValueError("Settings must be numbers.")

    def on_measure(self):
        if self.busy:
            return
        label = self.v_label.get()
        txt = self.v_dist.get().strip()
        try:
            dist = float(txt) if txt else None
            if dist is not None and dist <= 0:
                raise ValueError
        except ValueError:
            messagebox.showerror("Distance", "Distance must be a positive number in metres.")
            return
        if label == "on" and dist is None:
            messagebox.showerror("Distance", "A calibration point (label 'on') needs its distance.")
            return
        try:
            gain, thr, caps, rep = self._settings()
        except ValueError as e:
            messagebox.showerror("Settings", str(e))
            return
        self._set_busy(True)
        threading.Thread(target=self._measure_worker, args=(dist, label, gain, thr, caps, rep),
                         daemon=True).start()

    def _measure_worker(self, dist, label, gain, thr, caps, rep):
        try:
            self.q.put(("status", "Connecting to Pluto B ..."))
            self.rxr.connect(gain)
            packets, noises, rejected = [], [], 0
            for k in range(rep):
                if k:
                    for s in range(5, 0, -1):
                        self.q.put(("status", f"batch {k}/{rep} done, {len(packets)} packets - next in {s} s"))
                        time.sleep(1)
                self.q.put(("status", f"measuring batch {k + 1}/{rep} ..."))
                pk, nz, rj = self.rxr.capture(caps, thr)
                packets += pk
                noises += nz
                rejected += rj
            s = summarize(packets, noises, b.MIN_PACKETS)
            row = {"timestamp": datetime.now().isoformat(timespec="seconds"), "label": label,
                   "distance_m": "" if dist is None else dist, "tx_power": TX_POWER,
                   "rx_gain_db": gain, "threshold_db": thr, "captures": caps * rep,
                   "packets": s["packets"], "rejected": rejected,
                   "power_dbfs": f"{s['power_dbfs']:.3f}", "power_std_db": f"{s['std_db']:.3f}",
                   "snr_db": f"{s['snr_db']:.2f}", "noise_dbfs": f"{s['noise_dbfs']:.3f}",
                   "max_abs": f"{s['max_abs']:.0f}", "valid": s["valid"]}
            append_log(row)
            self.q.put(("result", (s, dist, gain)))
        except PermissionError:
            self.q.put(("error", f"Cannot write {LOG}.\nIs it open in Excel? Close it and measure again."))
        except Exception as e:
            self.rxr.close()
            self.q.put(("error", f"{type(e).__name__}: {e}\n\nIs Pluto B connected (USB) and no other "
                                 "program (ble_rx.py) using it?"))

    def _show_result(self, s, dist, gain):
        def put(key, text, color=None):
            v, lab = self.res_vars[key]
            v.set(text)
            lab.configure(foreground=color or C_TEXT)

        put("Packets", f"{s['packets']}", None if s["packets"] >= b.MIN_PACKETS else C_BAD)
        put("Power", f"{s['power_dbfs']:.2f} dBFS")
        put("Spread", f"{s['std_db']:.2f} dB")
        put("SNR", f"{s['snr_db']:.1f} dB")
        put("Max |x|", f"{s['max_abs']:.0f}/2048" + (" CLIP" if s["clipping"] else ""),
            C_BAD if s["clipping"] else None)
        put("Valid", "yes" if s["valid"] else "NO", C_OK if s["valid"] else C_BAD)
        m = self.model
        if m and s["valid"] and float(m["rx_gain_db"]) == gain:
            d = distance_from(s["power_dbfs"], m)
            extra = f"  (true {dist:.2f}, err {100 * (d - dist) / dist:+.0f}%)" if dist else ""
            put("Estimate", f"{d:.2f} m{extra}")
        elif m and float(m["rx_gain_db"]) != gain:
            put("Estimate", "model uses another RX gain", C_MUTED)
        else:
            put("Estimate", "-", C_MUTED)
        msg = "Done." if s["valid"] else "Not valid: too few packets or clipping. Is the ESP32 powered?"
        self.v_status.set(msg)

    def on_fit(self):
        try:
            model = fit_model(read_log())
        except ValueError as e:
            messagebox.showerror("Fit model", str(e))
            return
        with open(MODEL, "w") as fh:
            json.dump(model, fh, indent=2)
        self.refresh()
        self.v_status.set(f"Model saved: n = {model['n']:.2f}, sigma = {model['sigma_db']:.2f} dB")

    def on_three(self):
        m = self.model
        if not m:
            messagebox.showinfo("3-position estimate", "Fit a model first.")
            return
        rows = [r for r in self.rows if r["label"] in ("test", "blind") and r["valid"] == "True"][-3:]
        if len(rows) < 3:
            messagebox.showinfo("3-position estimate",
                                "Needs the last 3 valid test/blind rows.\nMeasure 3 times, moving the "
                                "ESP32 about 5 cm between them.")
            return
        p = 10 * np.log10(np.mean([10 ** (float(r["power_dbfs"]) / 10) for r in rows]))
        d = distance_from(p, m)
        true = [float(r["distance_m"]) for r in rows if r["distance_m"]]
        msg = (f"Rows: {', '.join(r['timestamp'][11:] for r in rows)}\n"
               f"Average power: {p:.2f} dBFS\n\nESTIMATED DISTANCE: {d:.2f} m")
        if true:
            t = float(np.mean(true))
            msg += f"\nTrue (mean of rows): {t:.2f} m  ->  error {100 * (d - t) / t:+.1f}%"
        self.live_est = d
        self.draw()
        messagebox.showinfo("3-position estimate", msg)

    def on_delete(self):
        sel = self.tree.selection()
        if not sel or self.busy:
            return
        i = int(sel[0])
        r = self.rows[i]
        if not messagebox.askyesno("Delete row", f"Delete this row from the log?\n\n{r['timestamp']}  "
                                                 f"{r['label']}  {r['distance_m'] or '-'} m  {r['power_dbfs']} dBFS"):
            return
        try:
            write_log([x for j, x in enumerate(self.rows) if j != i])
        except PermissionError:
            messagebox.showerror("Delete row", "The log is open in another program (Excel?).")
            return
        self.refresh()

    def on_live(self):
        if self.live_on:
            self.live_on = False
            self.b_live.configure(text="Stopping ...")
            return
        if self.busy:
            return
        if not self.model:
            messagebox.showinfo("Live", "Fit a model first.")
            return
        try:
            gain, thr, _, _ = self._settings()
        except ValueError as e:
            messagebox.showerror("Settings", str(e))
            return
        if float(self.model["rx_gain_db"]) != gain:
            messagebox.showerror("Live", f"The model was made with RX gain {self.model['rx_gain_db']:g} dB.\n"
                                         "Set the same gain.")
            return
        self.live_on = True
        self._set_busy(True, live=True)
        threading.Thread(target=self._live_worker, args=(gain, thr, dict(self.model)), daemon=True).start()

    def _live_worker(self, gain, thr, model):
        hist = collections.deque(maxlen=LIVE_SMOOTH)
        try:
            self.rxr.connect(gain)
            first = True
            while self.live_on:
                pk, nz, _ = self.rxr.capture(LIVE_CAPTURES, thr, flush=first)
                first = False
                s = summarize(pk, nz, LIVE_MIN_PACKETS)
                if s["valid"]:
                    hist.append(10 ** (s["power_dbfs"] / 10))
                    p = 10 * np.log10(np.mean(hist))
                    self.q.put(("live", (distance_from(p, model), p, s["packets"], len(hist))))
                else:
                    self.q.put(("live", (None, None, s["packets"], len(hist))))
        except Exception as e:
            self.rxr.close()
            self.q.put(("error", f"{type(e).__name__}: {e}"))
        finally:
            self.q.put(("live_stop", None))

    def _set_busy(self, busy, live=False):
        self.busy = busy
        self.b_measure.configure(state="disabled" if busy else "normal")
        if live:
            self.b_live.configure(text="Stop live")
        elif not busy:
            self.b_live.configure(text="Start live", state="normal")
        else:
            self.b_live.configure(state="disabled")

    # ---------- worker -> GUI messages
    def _poll(self):
        try:
            while True:
                kind, data = self.q.get_nowait()
                if kind == "status":
                    self.v_status.set(data)
                elif kind == "result":
                    self._set_busy(False)
                    self.refresh()
                    self._show_result(*data)
                elif kind == "error":
                    self.live_on = False
                    self._set_busy(False)
                    self.v_status.set("Error - see message")
                    messagebox.showerror("Receiver", data)
                elif kind == "live":
                    d, p, npk, nh = data
                    if d is None:
                        self.v_live_info.set(f"no ESP32 signal ({npk} packets)")
                    else:
                        self.v_live.set(f"{d:.2f} m")
                        self.v_live_info.set(f"{p:.1f} dBFS, {npk} packets, avg of {nh}")
                        old = self.live_est
                        self.live_est = d
                        if old is None or abs(old - d) > 0.02:
                            self.draw()
                elif kind == "live_stop":
                    self.live_on = False
                    self._set_busy(False)
                    self.v_status.set("Live stopped")
        except queue.Empty:
            pass
        self.after(100, self._poll)

    def _on_close(self):
        self.live_on = False
        if self.busy:
            time.sleep(1.0)
        self.rxr.close()
        self.destroy()


if __name__ == "__main__":
    App().mainloop()
