import json
import time
import threading
from datetime import datetime
import tkinter as tk
from tkinter import ttk, messagebox
import serial
import serial.tools.list_ports


POWER_OPTIONS = ["-12", "-9", "-6", "-3", "0", "+3", "+6", "+9"]


class BLEBeaconControllerGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("ESP32 BLE V2X Ranging TX Controller")
        self.root.geometry("780x590")
        self.root.configure(bg="#12161f")

        self.ser = None
        self.running = False

        # حالة الإرسال والعداد التقديري
        self.tx_active = False
        self.tx_segment_start = None
        self.accumulated_tx_s = 0.0
        self.avg_period_s = 0.025  # 20 ms + ~5 ms avg BLE advDelay
        self.last_data = {}

        self._build_styles()
        self._build_ui()
        self.refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self._tick_timer()

    def _build_styles(self):
        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TFrame", background="#12161f")
        style.configure("Card.TFrame", background="#1c2331", relief="flat")
        style.configure("TLabel", background="#12161f", foreground="#e6edf3", font=("Segoe UI", 10))
        style.configure("CardTitle.TLabel", background="#1c2331", foreground="#8b949e", font=("Segoe UI", 9, "bold"))
        style.configure("TButton", font=("Segoe UI", 10, "bold"), padding=6)

    def _build_ui(self):
        # --- شريط الاتصال ---
        top = ttk.Frame(self.root, padding=10)
        top.pack(fill="x")

        ttk.Label(top, text="COM Port:").pack(side="left", padx=(0, 6))
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=14, state="readonly")
        self.port_combo.pack(side="left", padx=4)

        ttk.Button(top, text="Refresh", command=self.refresh_ports).pack(side="left", padx=4)
        self.conn_btn = ttk.Button(top, text="Connect", command=self.toggle_connection)
        self.conn_btn.pack(side="left", padx=4)

        self.status_lbl = tk.Label(
            top, text="DISCONNECTED", bg="#30363d", fg="#f85149",
            font=("Consolas", 10, "bold"), padx=12, pady=4
        )
        self.status_lbl.pack(side="right")

        # --- كروت القياسات ---
        cards = ttk.Frame(self.root, padding=(10, 4))
        cards.pack(fill="x")
        for i in range(4):
            cards.columnconfigure(i, weight=1)

        self.val_count = self._make_card(cards, 0, "EST. SIGNALS SENT", "0", "#3fb950")
        self.val_freq = self._make_card(cards, 1, "BLE CHANNEL / FREQ", "Ch 39 | 2480 MHz", "#58a6ff")
        self.val_pwr = self._make_card(cards, 2, "FIXED TX POWER", "-- dBm", "#d29922")
        self.val_rate = self._make_card(cards, 3, "AVG BURST RATE", "-- pkt/s", "#bc8cff")

        # --- شريط التفاصيل التقنية ---
        info_bar = ttk.Frame(self.root, style="Card.TFrame", padding=10)
        info_bar.pack(fill="x", padx=10, pady=(6, 10))
        self.meta_lbl = tk.Label(
            info_bar,
            text="Protocol: BLE ADV_TYPE_IND (GFSK)  |  Payload: 31 B (~376 us)  |  Interval: 20-30 ms  |  Uptime: 0.0 s",
            bg="#1c2331", fg="#c9d1d9", font=("Consolas", 9)
        )
        self.meta_lbl.pack(anchor="w")

        # --- لوحة التحكم ---
        ctrl = ttk.Frame(self.root, style="Card.TFrame", padding=12)
        ctrl.pack(fill="x", padx=10, pady=4)

        # صف 1: تشغيل/إيقاف وتغيير الـ Gain/Power
        row1 = ttk.Frame(ctrl, style="Card.TFrame")
        row1.pack(fill="x", pady=(0, 10))

        tk.Button(
            row1, text="START TX", bg="#238636", fg="white",
            font=("Segoe UI", 10, "bold"), width=12, command=lambda: self.send_cmd("START")
        ).pack(side="left", padx=(0, 8))

        tk.Button(
            row1, text="STOP TX", bg="#da3633", fg="white",
            font=("Segoe UI", 10, "bold"), width=12, command=lambda: self.send_cmd("STOP")
        ).pack(side="left", padx=(0, 20))

        ttk.Label(row1, text="TX Power (dBm):", style="CardTitle.TLabel").pack(side="left", padx=(0, 6))
        self.pwr_var = tk.StringVar(value="0")
        ttk.Combobox(row1, textvariable=self.pwr_var, values=POWER_OPTIONS, width=6, state="readonly").pack(side="left", padx=(0, 8))
        ttk.Button(row1, text="Set Power", command=self.apply_power).pack(side="left", padx=(0, 12))

        ttk.Button(row1, text="Reset Counter", command=self.reset_counter).pack(side="left")

        # صف 2: تسجيل نقاط الـ Calibration
        row2 = ttk.Frame(ctrl, style="Card.TFrame")
        row2.pack(fill="x")

        ttk.Label(row2, text="Position / Distance:", style="CardTitle.TLabel").pack(side="left", padx=(0, 6))
        self.pos_var = tk.StringVar(value="d = 1.0 m")
        ttk.Entry(row2, textvariable=self.pos_var, width=22).pack(side="left", padx=(0, 8))
        ttk.Button(row2, text="Log Cal Point", command=self.log_calibration_point).pack(side="left", padx=(0, 16))
        ttk.Button(row2, text="Sync Status", command=lambda: self.send_cmd("STATUS")).pack(side="left")

        # --- سجل الأحداث ---
        log_frame = ttk.Frame(self.root, padding=10)
        log_frame.pack(fill="both", expand=True)

        ttk.Label(log_frame, text="Calibration & Telemetry Log:").pack(anchor="w", pady=(0, 4))
        self.log_box = tk.Text(
            log_frame, bg="#0d1117", fg="#c9d1d9",
            font=("Consolas", 9), height=12, state="disabled"
        )
        self.log_box.pack(fill="both", expand=True)

    def _make_card(self, parent, col, title, default_val, color):
        frame = ttk.Frame(parent, style="Card.TFrame", padding=12)
        frame.grid(row=0, column=col, sticky="nsew", padx=4)
        ttk.Label(frame, text=title, style="CardTitle.TLabel").pack(anchor="w")
        val_lbl = tk.Label(frame, text=default_val, bg="#1c2331", fg=color, font=("Consolas", 14, "bold"))
        val_lbl.pack(anchor="w", pady=(6, 0))
        return val_lbl

    def log(self, msg):
        ts = datetime.now().strftime("%H:%M:%S")
        self.log_box.configure(state="normal")
        self.log_box.insert("end", f"[{ts}] {msg}\n")
        self.log_box.see("end")
        self.log_box.configure(state="disabled")

    def refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def toggle_connection(self):
        if self.ser and self.ser.is_open:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        port = self.port_var.get()
        if not port:
            messagebox.showwarning("Port", "اختار الـ COM Port بتاع الـ ESP32 الأول.")
            return
        try:
            self.ser = serial.Serial(port, 115200, timeout=0.5)
            self.running = True
            self.tx_active = False
            self.tx_segment_start = None
            self.accumulated_tx_s = 0.0
            self.conn_btn.configure(text="Disconnect")
            self.status_lbl.configure(text="CONNECTED...", fg="#d29922")
            self.log(f"Connected to {port} @ 115200 baud")
            threading.Thread(target=self.read_loop, daemon=True).start()
            self.root.after(400, lambda: self.send_cmd("STATUS", silent=True))
        except Exception as e:
            messagebox.showerror("Connection Error", str(e))

    def disconnect(self):
        self.running = False
        self._set_tx_state(False)
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.conn_btn.configure(text="Connect")
        self.status_lbl.configure(text="DISCONNECTED", fg="#f85149")
        self.val_rate.configure(text="-- pkt/s")
        self.log("Disconnected.")

    def send_cmd(self, cmd, silent=False):
        if not (self.ser and self.ser.is_open):
            if not silent:
                messagebox.showwarning("Not Connected", "وصّل الـ ESP32 الأول.")
            return
        try:
            self.ser.write((cmd + "\n").encode("utf-8"))
            if not silent:
                self.log(f"CMD -> {cmd}")
        except Exception as e:
            self.log(f"Write error: {e}")

    def apply_power(self):
        val = int(self.pwr_var.get())
        self.send_cmd(f"PWR:{val}")

    def reset_counter(self):
        self.accumulated_tx_s = 0.0
        self.tx_segment_start = time.monotonic() if self.tx_active else None
        self.val_count.configure(text="~0" if self.tx_active else "0")
        self.log("Estimated packet counter reset to 0.")

    def _set_tx_state(self, active):
        now = time.monotonic()
        if active and not self.tx_active:
            self.tx_segment_start = now
        elif not active and self.tx_active:
            if self.tx_segment_start is not None:
                self.accumulated_tx_s += max(0.0, now - self.tx_segment_start)
            self.tx_segment_start = None
        self.tx_active = active

    def get_total_tx_seconds(self):
        total = self.accumulated_tx_s
        if self.tx_active and self.tx_segment_start is not None:
            total += max(0.0, time.monotonic() - self.tx_segment_start)
        return total

    def get_estimated_count(self):
        return int(self.get_total_tx_seconds() / self.avg_period_s)

    def log_calibration_point(self):
        d = self.last_data
        note = self.pos_var.get().strip()
        est_cnt = self.get_estimated_count()
        state = "ACTIVE" if self.tx_active else "STOPPED"
        pwr = d.get("pwr_dbm", "--")
        pwr_str = f"{pwr:+d} dBm" if isinstance(pwr, int) and pwr != 0 else f"{pwr} dBm"
        self.log(
            f"CAL POINT [{note}] | State={state} | Ch {d.get('ch', 39)} ({d.get('freq_mhz', 2480)} MHz) | "
            f"TX_Pwr={pwr_str} | Est_Pkts=~{est_cnt:,}"
        )

    def read_loop(self):
        while self.running and self.ser and self.ser.is_open:
            try:
                line = self.ser.readline().decode("utf-8", errors="ignore").strip()
                if not line:
                    continue
                if line.startswith("{") and line.endswith("}"):
                    data = json.loads(line)
                    self.root.after(0, self.update_ui, data)
                else:
                    self.root.after(0, self.log, f"ESP32: {line}")
            except serial.SerialException:
                self.root.after(0, self.disconnect)
                break
            except Exception:
                pass

    def update_ui(self, d):
        if "error" in d:
            self.log(f"ESP32 ERROR: {d['error']}")
            return

        prev_pwr = self.last_data.get("pwr_dbm")
        prev_tx = self.last_data.get("tx")
        self.last_data = d

        tx_on = d.get("tx", 0) == 1
        self._set_tx_state(tx_on)

        int_ms = d.get("int_ms", 20)
        self.avg_period_s = (int_ms + 5.0) / 1000.0
        rate = (1.0 / self.avg_period_s) if tx_on else 0.0

        pwr_dbm = d.get("pwr_dbm", 0)
        pwr_lvl = d.get("pwr_lvl", 0)
        pwr_str = f"{pwr_dbm:+d} dBm" if pwr_dbm != 0 else "0 dBm"

        self.val_freq.configure(text=f"Ch {d.get('ch', 39)} | {d.get('freq_mhz', 2480)} MHz")
        self.val_pwr.configure(text=f"{pwr_str} (L{pwr_lvl})")
        self.val_rate.configure(text=f"~{rate:.1f} pkt/s" if tx_on else "0.0 pkt/s")

        if tx_on:
            self.status_lbl.configure(text="BLE TX ACTIVE", fg="#3fb950")
        else:
            self.status_lbl.configure(text="BLE TX STOPPED", fg="#d29922")

        self.meta_lbl.configure(
            text=(
                f"Protocol: BLE ADV_TYPE_IND (GFSK)  |  Payload: {d.get('len', 31)} B (~376 us)  |  "
                f"Interval: {int_ms}-{int_ms + 10} ms  |  Err: {d.get('err', 0)}  |  Uptime: {d.get('uptime_s', 0.0)} s"
            )
        )

        # تسجيل تلقائي في الـ Log لما الباور أو حالة الإرسال تتغير فعلياً
        if prev_tx is not None and prev_tx != d.get("tx"):
            self.log(f"STATE -> {'BLE TX ACTIVE' if tx_on else 'BLE TX STOPPED'}")
        if prev_pwr is not None and prev_pwr != pwr_dbm:
            self.log(f"CONFIRMED TX POWER -> {pwr_str} (HW Level {pwr_lvl})")

    def _tick_timer(self):
        if self.running:
            est_cnt = self.get_estimated_count()
            self.val_count.configure(text=f"~{est_cnt:,}" if est_cnt > 0 else "0")
        self.root.after(200, self._tick_timer)

    def on_close(self):
        self.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = BLEBeaconControllerGUI(root)
    root.mainloop()