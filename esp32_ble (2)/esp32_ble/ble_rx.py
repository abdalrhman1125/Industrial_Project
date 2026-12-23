"""Pluto RX for ESP32 BLE beacons: detect packets in time, measure their power.

The ESP32 (esp32_tx.ino) sends ~376 us BLE advertising packets on channel 39
(2480 MHz) every ~20-30 ms. Unlike the continuous Pluto tone, the signal is
present only ~2% of the time, so power is measured per PACKET:

  1. Tune the LO 1 MHz below the channel (2479 MHz), so the packet sits at
     +1 MHz, away from the Pluto's DC/LO leakage.
  2. Shift +1 MHz to 0 and low-pass (+/-600 kHz) -> only the BLE channel.
  3. Power in 20 us windows. Noise = median window power (packets are rare).
  4. A packet = a run of windows above noise + THRESHOLD_DB lasting
     380-460 us (our 31-byte ESP32 packet); other lengths are rejected
     (other BLE devices, Wi-Fi, spikes).
  5. Wideband check on the raw burst: Wi-Fi spreads over the whole band,
     BLE stays within ~1 MHz -> wideband bursts are rejected.
  6. Packet power = mean of its inner windows minus noise. Reported value =
     linear mean over all packets, in dBFS (relative to ADC full scale).

    py esp32_ble/ble_rx.py --distance 1.0             # calibration point
    py esp32_ble/ble_rx.py --label test --distance 1.6
    py esp32_ble/ble_rx.py --plot                     # see bursts + threshold
    py esp32_ble/ble_rx.py --threshold-db 8           # threshold sensitivity check

Each run appends one row to esp32_ble/ble_calibration_log.csv.
"""
import argparse
import csv
import gc
import json
import os
import time
from datetime import datetime

import adi
import iio
import numpy as np

PLUTO_B_SERIAL = "10447308e30b0018efff2f0099c7964144"   # RX Pluto

FS = 4_000_000
CHANNEL_HZ = 2_480_000_000        # BLE advertising channel 39
OFFSET = 1_000_000
FC = CHANNEL_HZ - OFFSET          # LO 2479 MHz -> packet at +1 MHz
RX_BW = 3_000_000
RX_BUF = 262144                   # 65.5 ms per capture -> ~2-3 packets
FLUSH_READS = 2

WIN = 80                          # 20 us windows at 4 MSPS
CUTOFF_HZ = 600_000               # BLE 1M PHY main lobe fits in +/-600 kHz
MIN_BURST_US, MAX_BURST_US = 380, 460  # ESP32 31-byte ADV_IND measures 400-440 us; other BLE devices are shorter
WIDEBAND_MAX_RATIO = 0.3          # out-of-channel / in-channel power on the burst
MIN_PACKETS = 20                  # a measurement needs at least this many packets
ADC_FS = 2048.0

HERE = os.path.dirname(os.path.abspath(__file__))
LOG_PATH = os.path.join(HERE, "ble_calibration_log.csv")
MODEL_PATH = os.path.join(HERE, "ble_pathloss_model.json")

_taps = None


def lowpass_taps():
    global _taps
    if _taps is None:
        n = np.arange(-60, 61)
        h = 2 * CUTOFF_HZ / FS * np.sinc(2 * CUTOFF_HZ / FS * n) * np.hamming(len(n))
        _taps = h / h.sum()       # unity gain in the passband
    return _taps


def find_usb_uri(serial):
    for uri, desc in iio.scan_contexts().items():
        if uri.startswith("usb:") and serial in desc:
            return uri
    raise RuntimeError(f"Pluto with serial {serial} not found on USB")


def detect_packets(x, threshold_db):
    """Return (packets, noise_window_power, window_power, keep_runs, rejected)."""
    n = len(x)
    t = np.arange(n)
    y = np.convolve(x * np.exp(-2j * np.pi * OFFSET * t / FS), lowpass_taps(), mode="same")
    nw = n // WIN
    pw = np.mean(np.abs(y[:nw * WIN].reshape(nw, WIN)) ** 2, axis=1)
    noise = np.median(pw)
    above = pw > noise * 10 ** (threshold_db / 10)

    edges = np.diff(np.r_[0, above.astype(int), 0])
    starts, ends = np.where(edges == 1)[0], np.where(edges == -1)[0]
    packets, runs, rejected = [], [], 0
    win_us = WIN / FS * 1e6
    for s, e in zip(starts, ends):
        dur = (e - s) * win_us
        if s == 0 or e == nw:                       # cut by the capture edge
            continue
        if not (MIN_BURST_US <= dur <= MAX_BURST_US):
            rejected += 1
            continue
        raw = x[s * WIN:e * WIN]
        X = np.fft.fftshift(np.fft.fft(raw * np.hanning(len(raw))))
        f = np.fft.fftshift(np.fft.fftfreq(len(raw), 1 / FS))
        d = np.abs(f - OFFSET)
        p_in = np.sum(np.abs(X[d < CUTOFF_HZ]) ** 2)
        p_out = np.sum(np.abs(X[(d > 1.5 * CUTOFF_HZ) & (np.abs(f) > 150_000)]) ** 2)
        if p_out > WIDEBAND_MAX_RATIO * p_in:       # Wi-Fi / wideband interference
            rejected += 1
            continue
        inner = pw[s + 1:e - 1] if e - s > 2 else pw[s:e]
        p = max(np.mean(inner) - noise, 1e-30)
        packets.append({"p": p, "snr_db": 10 * np.log10(p / noise), "dur_us": dur,
                        "max_abs": float(np.max(np.abs(np.r_[raw.real, raw.imag])))})
        runs.append((s, e))
    return packets, noise, pw, runs, rejected


def main():
    ap = argparse.ArgumentParser(description="Pluto receiver for ESP32 BLE beacons")
    ap.add_argument("--distance", type=float, help="TX-RX distance in metres")
    ap.add_argument("--label", default="on", help="on (calibration) / test / blind / off")
    ap.add_argument("--tx-power", default="0dBm", help="ESP32 TX power set in the sketch (logged only)")
    ap.add_argument("--rx-gain", type=float, default=50, help="Pluto RX gain dB (keep fixed for a calibration)")
    ap.add_argument("--threshold-db", type=float, default=10, help="packet detection threshold above noise")
    ap.add_argument("--captures", type=int, default=15, help="captures per batch (65.5 ms each)")
    ap.add_argument("--repeat", type=int, default=3)
    ap.add_argument("--interval", type=float, default=5)
    ap.add_argument("--uri")
    ap.add_argument("--plot", action="store_true", help="plot one capture: window power, threshold, packets")
    ap.add_argument("--log", default=LOG_PATH)
    args = ap.parse_args()

    uri = args.uri or find_usb_uri(PLUTO_B_SERIAL)
    rx = adi.Pluto(uri=uri)
    rx.sample_rate = FS
    rx.rx_lo = FC
    rx.rx_rf_bandwidth = RX_BW
    rx.rx_buffer_size = RX_BUF
    rx.gain_control_mode_chan0 = "manual"
    rx.rx_hardwaregain_chan0 = args.rx_gain
    rx._rxadc.set_kernel_buffers_count(1)
    print(f"RX {uri}  LO {rx.rx_lo / 1e6:.3f} MHz (BLE ch39 at {CHANNEL_HZ / 1e6:.0f} MHz)  "
          f"gain {rx.rx_hardwaregain_chan0} dB  threshold {args.threshold_db} dB")

    packets, noises, rejected, ncap = [], [], 0, 0
    plot_data = None
    try:
        for k in range(args.repeat):
            if k:
                time.sleep(args.interval)
            for _ in range(FLUSH_READS):
                rx.rx()
            for _ in range(args.captures):
                x = rx.rx()
                pk, noise, pw, runs, rej = detect_packets(x, args.threshold_db)
                packets += pk
                noises.append(noise)
                rejected += rej
                ncap += 1
                if plot_data is None and pk:
                    plot_data = (pw, noise, runs)
            if args.repeat > 1:
                print(f"batch {k + 1}/{args.repeat}: {len(packets)} packets so far")
    finally:
        rx.rx_destroy_buffer()
        gc.collect()

    noise_dbfs = 10 * np.log10(np.median(noises) / ADC_FS ** 2)
    print(f"\ncaptures  : {ncap}  ({ncap * RX_BUF / FS:.1f} s of signal)")
    print(f"packets   : {len(packets)} accepted, {rejected} bursts rejected (length/wideband)")
    print(f"noise/win : {noise_dbfs:7.2f} dBFS")

    ok = len(packets) >= MIN_PACKETS
    if packets:
        p = np.array([q["p"] for q in packets])
        p_db = 10 * np.log10(p / ADC_FS ** 2)
        power = 10 * np.log10(np.mean(p) / ADC_FS ** 2)
        snr = float(np.mean([q["snr_db"] for q in packets]))
        max_abs = max(q["max_abs"] for q in packets)
        print(f"packet SNR: mean {snr:5.1f} dB  min {min(q['snr_db'] for q in packets):5.1f} dB")
        print(f"packet len: median {np.median([q['dur_us'] for q in packets]):.0f} us (BLE adv ~376 us)")
        print(f"PACKET POWER: {power:7.2f} dBFS  (std {p_db.std():.2f} dB over packets)")
        print(f"max |x|   : {max_abs:.0f} of {ADC_FS:.0f}")
        if max_abs > 0.9 * ADC_FS:
            ok = False
            print("WARNING: packets near ADC full scale -> clipping. Lower --rx-gain or the ESP32 TX power.")
        if os.path.exists(MODEL_PATH) and ok:
            with open(MODEL_PATH) as fh:
                m = json.load(fh)
            if float(m["rx_gain_db"]) == args.rx_gain:
                d = m["d0_m"] * 10 ** ((m["p0_dbfs"] - power) / (10 * m["n"]))
                print(f"ESTIMATED DISTANCE (this position only): {d:.2f} m")
    else:
        power = snr = max_abs = float("nan")
        p_db = np.array([np.nan])
    if not ok:
        print(f"WARNING: fewer than {MIN_PACKETS} valid packets -> not reliable. Is the ESP32 on?"
              if args.label != "off" else "(no packets expected for this label)")

    new = not os.path.exists(args.log)
    with open(args.log, "a", newline="") as fh:
        wr = csv.writer(fh)
        if new:
            wr.writerow(["timestamp", "label", "distance_m", "tx_power", "rx_gain_db", "threshold_db",
                         "captures", "packets", "rejected", "power_dbfs", "power_std_db", "snr_db",
                         "noise_dbfs", "max_abs", "valid"])
        wr.writerow([datetime.now().isoformat(timespec="seconds"), args.label,
                     "" if args.distance is None else args.distance, args.tx_power, args.rx_gain,
                     args.threshold_db, ncap, len(packets), rejected, f"{power:.3f}",
                     f"{np.nanstd(p_db):.3f}", f"{snr:.2f}", f"{noise_dbfs:.3f}", f"{max_abs:.0f}", ok])
    print(f"\nLogged to {args.log}")

    if args.plot and plot_data:
        import matplotlib.pyplot as plt
        pw, noise, runs = plot_data
        tms = np.arange(len(pw)) * WIN / FS * 1e3
        plt.figure(figsize=(11, 5))
        plt.plot(tms, 10 * np.log10(pw / ADC_FS ** 2 + 1e-30), lw=1, label="window power")
        plt.axhline(10 * np.log10(noise / ADC_FS ** 2), color="gray", label="noise (median)")
        plt.axhline(10 * np.log10(noise * 10 ** (args.threshold_db / 10) / ADC_FS ** 2),
                    color="red", ls="--", label=f"threshold +{args.threshold_db:g} dB")
        for s, e in runs:
            plt.axvspan(tms[s], tms[e - 1], color="green", alpha=0.2)
        plt.xlabel("Time (ms)")
        plt.ylabel("Power per 20 us window (dBFS)")
        plt.title("One capture: detected BLE packets (green)")
        plt.legend()
        plt.grid(True)
        plt.tight_layout()
        plt.show()

    del rx
    gc.collect()


if __name__ == "__main__":
    main()
