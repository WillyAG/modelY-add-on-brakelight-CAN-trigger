
// Works but locks up further uploads.
// Copyright (c) Sandeep Mistry. All rights reserved.
// Licensed under the MIT license. See LICENSE file in the project root for full license information.
// Customized for my use

#include <CAN.h>
#include <SPI.h>  // Helps ensure SPI is initialized properly

void setup() {
  Serial.begin(115200);  // Always init (fast, no harm in car)
  delay(2000);
  //while (!Serial) delay(10);
  // Clear buffers
  while (Serial.available()) Serial.read();
  Serial.flush();

  Serial.println("CAN Receiver Callback - Interrupt Test");

  // Your custom pins
  CAN.setPins(7, 5);           // CS=7, INT=5
  CAN.setClockFrequency(16E6); // Confirmed working in polling

  // Keep SPI slow for reliability
  CAN.setSPIFrequency(4000000);  // 4 MHz; try 8000000 if you want to speed up later

  Serial.print("Initializing CAN at 500 kbps... ");

  if (!CAN.begin(500E3)) {
    Serial.println("FAILED!");
    while (1) {
      delay(1000);
      Serial.println("Init failed - check hardware.");
    }
  }

  Serial.println("SUCCESS! CAN ready.");

  // Attach the callback - this enables interrupt handling
  CAN.onReceive(onReceive);

  Serial.println("Waiting for CAN messages via interrupt...");
  Serial.println("Send a message on the bus to see callback fire!");
}

void loop() {
  // Nothing here! The callback runs via interrupt when a message arrives.
  // You can add a heartbeat print if you want:
  // static unsigned long last = 0;
  // if (millis() - last > 5000) {
  //   Serial.println("Alive - waiting for interrupt...");
  //   last = millis();
  // }
}

// This function is called AUTOMATICALLY by the library's ISR when INT pin falls
void onReceive(int packetSize) {
  Serial.print("INTERRUPT! Received packet - size: ");
  Serial.print(packetSize);

  if (CAN.packetExtended()) {
    Serial.print(" (extended ID)");
  }
  if (CAN.packetRtr()) {
    Serial.print(" (RTR)");
  }

  Serial.print(" | ID: 0x");
  Serial.print(CAN.packetId(), HEX);

  Serial.print(" | Data: ");
  while (CAN.available()) {
    char c = CAN.read();
    if (isPrintable(c)) {
      Serial.print(c);
    } else {
      Serial.print("0x");
      Serial.print(c, HEX);
      Serial.print(" ");
    }
  }
  Serial.println();
}