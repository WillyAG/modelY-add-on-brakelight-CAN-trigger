#include <Arduino_FreeRTOS.h>

void myContinuousTask(void *pvParameters) {
  (void) pvParameters;
  for (;;) {
    Serial.println("Running in separate task!");
    vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial);
  Serial.println("FreeRTOS started");

  xTaskCreate(myContinuousTask, "MyTask", 256, NULL, 1, NULL);
}

void loop() {
  // Empty or do other non-blocking work
  delay(100);  // Just to keep loop() alive if needed
}