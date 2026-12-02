// CAN_selftest  -  BENCH ONLY. DO NOT CONNECT TO THE CAR WHILE THIS IS RUNNING.
//
// Checks the path ESP32 -> skpang TXD -> ADM3055E -> skpang RXD -> ESP32 without a car.
// The ESP32 sends a test frame and listens for its own frame coming back through the
// transceiver (TWAI "self test" mode needs no other node to acknowledge).
//
// Unlike the brakelight sketch, this one TRANSMITS (SILENT is held LOW), which is why
// it must only be run on the bench with the skpang board's CAN_H / CAN_L not connected
// to the car. Leaving CAN_H / CAN_L unconnected is fine.
//
// Arduino IDE: same Tools settings as the brakelight sketch
// (ESP32S3 Dev Module, Flash 4MB, PSRAM Disabled, USB CDC On Boot Enabled).
// Open the Serial Monitor at 115200.

#include "driver/twai.h"

#define CAN_TX_PIN      GPIO_NUM_1
#define CAN_RX_PIN      GPIO_NUM_2
#define CAN_SILENT_PIN  4
#define CAN_STBY_PIN    5

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\nCAN self test (bench only)");

  pinMode(CAN_STBY_PIN, OUTPUT);   digitalWrite(CAN_STBY_PIN, LOW);    // awake
  pinMode(CAN_SILENT_PIN, OUTPUT); digitalWrite(CAN_SILENT_PIN, LOW);  // allow transmit (bench only!)

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NO_ACK);
  twai_timing_config_t  t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t  f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  bool ok = twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;
  Serial.println(ok ? "TWAI started" : "TWAI start FAILED");

  Serial.printf("RXD idle level on GP2: %s (should be HIGH)\n", digitalRead(CAN_RX_PIN) ? "HIGH" : "LOW");
}

void loop() {
  static uint8_t n = 0;
  twai_message_t tx = {};
  tx.identifier = 0x123;
  tx.self = 1;                       // self-reception request
  tx.data_length_code = 2;
  tx.data[0] = 0xA5; tx.data[1] = n++;

  esp_err_t e = twai_transmit(&tx, pdMS_TO_TICKS(100));
  twai_message_t rx;
  bool got = false;
  if (e == ESP_OK) {
    unsigned long start = millis();
    while (millis() - start < 200) {
      if (twai_receive(&rx, pdMS_TO_TICKS(20)) == ESP_OK && rx.identifier == 0x123 && rx.data[1] == tx.data[1]) { got = true; break; }
    }
  }

  twai_status_info_t st;
  twai_get_status_info(&st);
  Serial.printf("send #%u: %s | %s | tx_err=%lu rx_err=%lu bus_err=%lu state=%d\n",
                tx.data[1], e == ESP_OK ? "sent" : "send FAILED",
                got ? "GOT IT BACK - wiring and transceiver OK" : "NOT received back",
                (unsigned long)st.tx_error_counter, (unsigned long)st.rx_error_counter,
                (unsigned long)st.bus_error_count, (int)st.state);

  if (st.state == TWAI_STATE_BUS_OFF) { twai_initiate_recovery(); delay(200); twai_start(); }
  delay(500);
}
