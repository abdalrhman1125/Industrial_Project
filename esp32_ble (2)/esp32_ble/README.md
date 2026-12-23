# ESP32 BLE beacon → Pluto RX ranging

A separate experiment. The code in `receiver/` (Pluto A → Pluto B, 2438 MHz tone) is unchanged.

| | |
|---|---|
| TX | ESP32 (classic, WROOM-32), BLE advertising on **channel 39 = 2480 MHz** only, every 20 ms, fixed power (0 dBm) |
| RX | Pluto B on this PC, LO 2479 MHz, packets detected in time |
| No second PC | The ESP32 runs on its own (USB power bank or charger) |

## Files

| File | What it does |
|---|---|
| `esp32_tx/esp32_tx.ino` | ESP32 sketch (Arduino IDE) |
| `ble_rx.py` | Measure the packet power at one position and log it to `ble_calibration_log.csv` |
| `ble_fit.py` | Fit the path-loss model and save `ble_pathloss_model.json` |

## 1. Program the ESP32

1. Arduino IDE → Boards Manager → install **esp32 by Espressif**.
2. Board: **ESP32 Dev Module**. Open `esp32_tx/esp32_tx.ino` → Upload.
3. Serial Monitor at 115200 baud must show:
   `Advertising on channel 39 (2480 MHz), every 20 ms, TX power fixed`

## 2. First check (1 m)

```powershell
py esp32_ble/ble_rx.py --label check --plot
```
- `packets` should be ≥ 20, with packet length around 376 µs.
- In the plot, every green band should be one packet, with nothing detected in the noise.
- If you see `clipping`, lower `--rx-gain` (default 50; 20 was too low to see the ESP32) or set `ESP_PWR_LVL_N6` in the sketch.

## 3. Calibration

Keep everything fixed for the whole calibration: ESP32 TX power, its **orientation**, its height, `--rx-gain` and `--threshold-db`.

**Orientation:** stand the ESP32 board **on its side** (board vertical, zigzag antenna end toward the Pluto) so its PCB antenna is vertical like the Pluto whip. Lying flat it is cross-polarized: 7.6 dB weaker at 2 m and the fit gave n = 0.99 (reflections dominate). That run is archived in `ble_calibration_log_flat.csv`.

**Height:** raise both the ESP32 and the Pluto to the same height, at least 0.5 m and ideally ~1 m (chairs, plastic tables, boxes; no metal). On the floor the ground sits inside the Fresnel zone (radius ~30 cm at 3 m): readings changed up to 9 dB over 5 cm and 1 m read the same as 2 m. That run is archived in `ble_calibration_log_floor_side.csv`.

```powershell
py esp32_ble/ble_rx.py --distance 1.0
py esp32_ble/ble_fit.py --plot
```
Use 3 positions per distance (±5 cm, since λ = 12 cm at 2480 MHz), for example 1, 2, 3, 4 m.

## 4. Threshold check

Repeat one position with `--threshold-db 8`, `10` and `12` (label `check`). The packet power should change by less than ~0.5 dB. If it changes more, the threshold is affecting the result.

## GUI (all steps in one window)

    py esp32_ble/ble_gui.py

Measure points (label `on` = calibration, `test`/`blind` = estimate), Fit model, 3-position estimate
(last 3 test/blind rows, move the ESP32 ±5 cm between them), Live distance, path-loss chart with hover,
log table with "Delete selected row". Uses the same `ble_calibration_log.csv` / `ble_pathloss_model.json`
as `ble_rx.py` / `ble_fit.py`. Don't run `ble_rx.py` at the same time (one program per Pluto).
