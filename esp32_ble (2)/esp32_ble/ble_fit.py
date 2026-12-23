"""Fit the log-distance path-loss model to the ESP32 BLE calibration log.

    P(d) = P(d0) - 10 * n * log10(d / d0),   d0 = 1 m

Uses rows with label=on and valid=True from ble_calibration_log.csv.
All rows must share the same ESP32 TX power, Pluto RX gain and threshold.

    py esp32_ble/ble_fit.py
    py esp32_ble/ble_fit.py --max-dist 6 --plot
"""
import argparse
import csv
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
LOG_PATH = os.path.join(HERE, "ble_calibration_log.csv")
MODEL_PATH = os.path.join(HERE, "ble_pathloss_model.json")
D0 = 1.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--max-dist", type=float)
    ap.add_argument("--no-save", action="store_true")
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()

    with open(LOG_PATH, newline="", encoding="utf-8-sig") as fh:
        rows = [r for r in csv.DictReader(fh)
                if r["label"] == "on" and r["distance_m"] and r["valid"] == "True"]
    if args.max_dist is not None:
        rows = [r for r in rows if float(r["distance_m"]) <= args.max_dist]
    if len(rows) < 3:
        raise SystemExit(f"Need at least 3 valid calibration rows, have {len(rows)}")

    setups = {(r["tx_power"], r["rx_gain_db"], r["threshold_db"]) for r in rows}
    if len(setups) > 1:
        raise SystemExit(f"Rows use different TX power / RX gain / threshold {setups} -- cannot fit together")

    d = np.array([float(r["distance_m"]) for r in rows])
    p = np.array([float(r["power_dbfs"]) for r in rows])
    x = -10 * np.log10(d / D0)
    (p0, n), *_ = np.linalg.lstsq(np.c_[np.ones_like(x), x], p, rcond=None)
    resid = p - (p0 + n * x)
    sigma = np.sqrt(np.sum(resid ** 2) / max(len(p) - 2, 1))
    spread = 10 ** (sigma / (10 * n))

    tx, rxg, th = next(iter(setups))
    print(f"valid rows : {len(rows)}   distances: {sorted(set(d.tolist()))}")
    print(f"ESP32 TX {tx}, Pluto RX gain {rxg} dB, threshold {th} dB")
    print(f"\nP(d0=1 m)  = {p0:.2f} dBFS")
    print(f"n          = {n:.2f}      (free space = 2)")
    print(f"sigma      = {sigma:.2f} dB  -> distance accuracy about +/-{100 * (spread - 1):.0f}%")
    print(f"\n{'dist m':>7} {'meas dBFS':>10} {'model':>8} {'resid':>6} {'d_est m':>8} {'err %':>6}")
    for di, pi, ri in sorted(zip(d, p, resid)):
        de = D0 * 10 ** ((p0 - pi) / (10 * n))
        print(f"{di:7.2f} {pi:10.2f} {pi - ri:8.2f} {ri:6.2f} {de:8.2f} {100 * (de - di) / di:6.0f}")

    if not args.no_save:
        model = {"p0_dbfs": round(float(p0), 3), "n": round(float(n), 4), "d0_m": D0,
                 "sigma_db": round(float(sigma), 3), "tx_power": tx, "rx_gain_db": float(rxg),
                 "threshold_db": float(th), "points": len(rows),
                 "d_min_m": float(d.min()), "d_max_m": float(d.max())}
        with open(MODEL_PATH, "w") as fh:
            json.dump(model, fh, indent=2)
        print(f"\nModel saved: {MODEL_PATH}")

    if args.plot:
        import matplotlib.pyplot as plt
        dd = np.linspace(d.min() * 0.8, d.max() * 1.2, 100)
        plt.semilogx(d, p, "o", label="measured")
        plt.semilogx(dd, p0 - 10 * n * np.log10(dd / D0), label=f"fit n={n:.2f}")
        plt.xlabel("Distance (m)")
        plt.ylabel("Packet power (dBFS)")
        plt.grid(True, which="both")
        plt.legend()
        plt.tight_layout()
        plt.show()


if __name__ == "__main__":
    main()
