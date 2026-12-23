// ESP32 BLE beacon transmitter for RSSI ranging (Cognitive V2X)
// Interactive Serial control: START, STOP, PWR:<dBm>, STATUS
// Channel 39 = 2480 MHz, 31-byte payload, 20 ms interval
// Libraries Define
#include <BLE.h>
#include <esp_bt.h>
#include <esp_gap_ble_api.h>
// Variables Define
static esp_power_level_t currentPower = ESP_PWR_LVL_N0; 
static esp_ble_adv_params_t advParams;

static volatile bool isAdvertising = false;
static volatile bool stateChanged = false;
static volatile int lastAdvErr = 0;

static String cmdBuffer = "";
static uint32_t lastReportMs = 0;

// 31-byte advertising payload: flags (3 bytes) + manufacturer data (28 bytes)
static uint8_t advData[31] = {
  0x02, 0x01, 0x06,
  0x1B, 0xFF,
  0xFF, 0xFF,
  'V', '2', 'X', '-', 'R', 'A', 'N', 'G', 'I', 'N', 'G',
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

int levelToDbm(esp_power_level_t lvl) {
  switch (lvl) {
    case ESP_PWR_LVL_N12: return -12;
    case ESP_PWR_LVL_N9:  return -9;
    case ESP_PWR_LVL_N6:  return -6;
    case ESP_PWR_LVL_N3:  return -3;
    case ESP_PWR_LVL_N0:  return 0;
    case ESP_PWR_LVL_P3:  return 3;
    case ESP_PWR_LVL_P6:  return 6;
    case ESP_PWR_LVL_P9:  return 9;
    default:              return 0;
  }
}

bool dbmToLevel(int dbm, esp_power_level_t &outLvl) {
  switch (dbm) {
    case -12: outLvl = ESP_PWR_LVL_N12; return true;
    case -9:  outLvl = ESP_PWR_LVL_N9;  return true;
    case -6:  outLvl = ESP_PWR_LVL_N6;  return true;
    case -3:  outLvl = ESP_PWR_LVL_N3;  return true;
    case 0:   outLvl = ESP_PWR_LVL_N0;  return true;
    case 3:   outLvl = ESP_PWR_LVL_P3;  return true;
    case 6:   outLvl = ESP_PWR_LVL_P6;  return true;
    case 9:   outLvl = ESP_PWR_LVL_P9;  return true;
    default:  return false;
  }
}

void sendStatusJSON() {
  esp_power_level_t actualLvl = esp_ble_tx_power_get(ESP_BLE_PWR_TYPE_ADV);
  int actualDbm = levelToDbm(actualLvl);

  Serial.print("{\"tx\":");
  Serial.print(isAdvertising ? 1 : 0);
  Serial.print(",\"ch\":39");
  Serial.print(",\"freq_mhz\":2480");
  Serial.print(",\"int_ms\":20");
  Serial.print(",\"len\":31");
  Serial.print(",\"pwr_dbm\":");
  Serial.print(actualDbm);
  Serial.print(",\"pwr_lvl\":");
  Serial.print((int)actualLvl);
  Serial.print(",\"err\":");
  Serial.print(lastAdvErr);
  Serial.print(",\"uptime_s\":");
  Serial.print(millis() / 1000.0f, 1);
  Serial.println("}");
}

static void gapHandler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
  if (event == ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT) {
    esp_ble_gap_start_advertising(&advParams);
  } else if (event == ESP_GAP_BLE_ADV_START_COMPLETE_EVT) {
    if (param->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS) {
      isAdvertising = true;
      lastAdvErr = 0;
    } else {
      isAdvertising = false;
      lastAdvErr = (int)param->adv_start_cmpl.status;
    }
    stateChanged = true;
  } else if (event == ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT) {
    if (param->adv_stop_cmpl.status == ESP_BT_STATUS_SUCCESS) {
      isAdvertising = false;
      lastAdvErr = 0;
    } else {
      lastAdvErr = (int)param->adv_stop_cmpl.status;
    }
    stateChanged = true;
  }
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd == "START") {
    if (!isAdvertising) {
      esp_ble_gap_start_advertising(&advParams);
    } else {
      sendStatusJSON();
    }
  } else if (cmd == "STOP") {
    if (isAdvertising) {
      esp_ble_gap_stop_advertising();
    } else {
      sendStatusJSON();
    }
  } else if (cmd.startsWith("PWR:")) {
    int reqDbm = cmd.substring(4).toInt();
    esp_power_level_t newLvl;
    if (dbmToLevel(reqDbm, newLvl)) {
      currentPower = newLvl;
      esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, currentPower);
      esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, currentPower);
      sendStatusJSON();
    } else {
      Serial.println("{\"error\":\"Invalid power. Use: -12,-9,-6,-3,0,3,6,9\"}");
    }
  } else if (cmd == "STATUS") {
    sendStatusJSON();
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\nESP32 V2X ranging beacon (Interactive BLE TX)");

  BTStatus st = BLE.begin("V2X-TX");
  if (!st) {
    Serial.printf("{\"error\":\"BLE init FAILED (%s)\"}\n", st.toString());
    while (true) delay(1000);
  }

  BLE.setCustomGapHandler([](void *event, void *arg) -> int {
    gapHandler(*static_cast<esp_gap_ble_cb_event_t *>(event),
               static_cast<esp_ble_gap_cb_param_t *>(arg));
    return 0;
  });

  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, currentPower);
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, currentPower);

  memset(&advParams, 0, sizeof(advParams));
  advParams.adv_int_min = 0x20;                
  advParams.adv_int_max = 0x20;
  advParams.adv_type = ADV_TYPE_IND;
  advParams.own_addr_type = BLE_ADDR_TYPE_PUBLIC;
  advParams.channel_map = ADV_CHNL_39;         
  advParams.adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY;

  esp_ble_gap_config_adv_data_raw(advData, sizeof(advData));
}

void loop() {
 
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      if (cmdBuffer.length() > 0) {
        handleCommand(cmdBuffer);
        cmdBuffer = "";
      }
    } else if (c != '\r') {
      cmdBuffer += c;
    }
  }

  if (stateChanged) {
    stateChanged = false;
    lastReportMs = millis();
    sendStatusJSON();
  }

  uint32_t now = millis();
  if (now - lastReportMs >= 1000) {
    lastReportMs = now;
    sendStatusJSON();
  }
}