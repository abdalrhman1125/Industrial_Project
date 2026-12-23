// ESP32 BLE beacon transmitter for RSSI ranging (Cognitive V2X)
//
// Sends BLE advertising packets on ONE channel only: channel 39 = 2480 MHz
// (above the Wi-Fi channels), every 20 ms, at a FIXED TX power.
// Each packet carries the maximum 31-byte payload (~376 us on air),
// so the Pluto receiver sees a short burst every ~20-30 ms.
//
// Board: classic ESP32 (ESP32-WROOM-32 / DevKit), Arduino-ESP32 core 4.x
// (new BLE library, Bluedroid host on classic ESP32). The legacy advertising
// API has no channel selection, so advertising is configured directly with
// the ESP-IDF GAP calls below.
// Upload, then open Serial Monitor at 115200 baud: it must print
// "Advertising on channel 39 (2480 MHz)".
//
// IMPORTANT for calibration: keep TX_POWER, the board orientation and
// its height FIXED. The PCB antenna is not omnidirectional.

#include <BLE.h>
#include <esp_bt.h>
#include <esp_gap_ble_api.h>

// Fixed TX power. Options: ESP_PWR_LVL_N12, N9, N6, N3, N0, P3, P6, P9 (dBm)
static const esp_power_level_t TX_POWER = ESP_PWR_LVL_N0;   // 0 dBm

static esp_ble_adv_params_t advParams;

// 31-byte advertising payload: flags (3 bytes) + manufacturer data (28 bytes)
static uint8_t advData[31] = {
  0x02, 0x01, 0x06,                         // AD: flags (LE general discoverable, BR/EDR not supported)
  0x1B, 0xFF,                               // AD: manufacturer specific data, length 27
  0xFF, 0xFF,                               // company ID 0xFFFF (reserved for testing)
  'V', '2', 'X', '-', 'R', 'A', 'N', 'G', 'I', 'N', 'G',
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static void gapHandler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
  if (event == ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT) {
    esp_ble_gap_start_advertising(&advParams);
  } else if (event == ESP_GAP_BLE_ADV_START_COMPLETE_EVT) {
    if (param->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS) {
      Serial.println("Advertising on channel 39 (2480 MHz), every 20 ms, TX power fixed");
    } else {
      Serial.printf("Advertising FAILED, status %d\n", param->adv_start_cmpl.status);
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\nESP32 V2X ranging beacon");

  BTStatus st = BLE.begin("V2X-TX");
  if (!st) {
    Serial.printf("BLE init FAILED (%s)\n", st.toString());
    while (true) delay(1000);
  }
  // Raw Bluedroid GAP events: event = esp_gap_ble_cb_event_t*, arg = esp_ble_gap_cb_param_t*
  BLE.setCustomGapHandler([](void *event, void *arg) -> int {
    gapHandler(*static_cast<esp_gap_ble_cb_event_t *>(event), static_cast<esp_ble_gap_cb_param_t *>(arg));
    return 0;
  });

  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, TX_POWER);
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, TX_POWER);

  memset(&advParams, 0, sizeof(advParams));
  advParams.adv_int_min = 0x20;                 // 0x20 * 0.625 ms = 20 ms
  advParams.adv_int_max = 0x20;
  advParams.adv_type = ADV_TYPE_IND;            // connectable type allows the 20 ms interval
  advParams.own_addr_type = BLE_ADDR_TYPE_PUBLIC;
  advParams.channel_map = ADV_CHNL_39;          // ONE channel only: 2480 MHz
  advParams.adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY;

  esp_ble_gap_config_adv_data_raw(advData, sizeof(advData));   // starts advertising when done
}

void loop() {
  delay(5000);
  Serial.printf("alive, TX power level %d (adv)\n", (int)esp_ble_tx_power_get(ESP_BLE_PWR_TYPE_ADV));
}
