#include <Wire.h>
#include <Adafruit_GPS.h>

Adafruit_GPS GPS(&Wire1);

#define SLEEP_SECONDS 60
#define LOCUS_DUMP_TIMEOUT 10000  // ms of silence before we assume dump is done
#define LOCUS_ERASE_SETTLE_MS 2000

RTC_DATA_ATTR bool hasSlept = false; // survives deep sleep

enum LocusEraseResult {
  LOCUS_ERASE_OK,
  LOCUS_ERASE_STATUS_READ_FAILED,
  LOCUS_ERASE_NOT_EMPTY
};

void printLocusStatusDetails() {
  Serial.printf("  Serial: %d\n", GPS.LOCUS_serial);
  Serial.printf("  Type: %d\n", GPS.LOCUS_type);
  Serial.printf("  Mode: 0x%02X\n", GPS.LOCUS_mode);
  Serial.printf("  Config: %d\n", GPS.LOCUS_config);
  Serial.printf("  Interval: %d\n", GPS.LOCUS_interval);
  Serial.printf("  Distance: %d\n", GPS.LOCUS_distance);
  Serial.printf("  Speed: %d\n", GPS.LOCUS_speed);
  Serial.printf("  Status: %s\n", GPS.LOCUS_status ? "LOGGING" : "OFF");
  Serial.printf("  Records: %d\n", GPS.LOCUS_records);
  Serial.printf("  Percent Full: %d%%\n", GPS.LOCUS_percent);
}

void haltWithError(const char *message) {
  Serial.println(message);
  Serial.println("[DONE] Halting.");
  while (true) delay(1000);
}

void goToSleep() {
  Serial.println("[ESP32] Going to deep sleep...");
  Serial.flush();

  esp_sleep_enable_timer_wakeup((uint64_t)SLEEP_SECONDS * 1000000ULL);
  esp_deep_sleep_start();
}

void drainPendingGpsOutput() {
  int drained = 0;
  unsigned long lastByteAt = millis();

  while (millis() - lastByteAt < 250) {
    char c = GPS.read();
    if (c) {
      drained++;
      lastByteAt = millis();
    } else {
      delay(10);
    }
  }

  Serial.printf("[GPS] Drained %d pending byte(s) before next command\n", drained);
}

LocusEraseResult eraseLocusFlash() {
  Serial.println("[LOCUS] Erasing flash...");
  GPS.sendCommand(PMTK_LOCUS_ERASE_FLASH);
  Serial.printf("[LOCUS] Waiting %d ms for erase to settle...\n", LOCUS_ERASE_SETTLE_MS);
  delay(LOCUS_ERASE_SETTLE_MS);

  Serial.println("[LOCUS] Reading status after erase...");
  if (!GPS.LOCUS_ReadStatus()) {
    Serial.println("[LOCUS] Failed to read status after erase");
    return LOCUS_ERASE_STATUS_READ_FAILED;
  }

  Serial.println("[LOCUS] Post-erase status:");
  printLocusStatusDetails();

  if (GPS.LOCUS_records == 0 && GPS.LOCUS_percent == 0) {
    return LOCUS_ERASE_OK;
  }

  return LOCUS_ERASE_NOT_EMPTY;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("\n=== GPS LOCUS TEST ===");

  Wire1.begin();
  Serial.println("[I2C] Wire1 initialized");

  if (!GPS.begin(GPS_DEFAULT_I2C_ADDR)) {
    haltWithError("[GPS] Failed to initialize!");
  }
  Serial.println("[GPS] Initialized");

  // Keep basic live data on so we can tell whether the module is still talking.
  GPS.sendCommand(PMTK_SET_NMEA_OUTPUT_RMCONLY);
  GPS.sendCommand(PMTK_SET_NMEA_UPDATE_1HZ);

  delay(500);

  if (!hasSlept) {
    Serial.println("[STATE] First boot");

    LocusEraseResult eraseResult = eraseLocusFlash();
    if (eraseResult == LOCUS_ERASE_STATUS_READ_FAILED) {
      haltWithError("[LOCUS] Erase failed: could not read status after erase");
    }
    if (eraseResult == LOCUS_ERASE_NOT_EMPTY) {
      haltWithError("[LOCUS] Erase failed: log still not empty after erase");
    }

    Serial.println("[LOCUS] Starting logger...");
    if (!GPS.LOCUS_StartLogger()) {
      haltWithError("[LOCUS] Logger start failed");
    }
    Serial.println("[LOCUS] Logger started successfully");

    hasSlept = true;

    Serial.printf("[ESP32] Sleeping for %d seconds...\n", SLEEP_SECONDS);
    delay(100); // let logs flush

    goToSleep();
  }

  // If we reach here, we woke from sleep
  Serial.println("[STATE] Woke from deep sleep");

  Serial.println("[LOCUS] Reading status...");
  if (GPS.LOCUS_ReadStatus()) {
    Serial.println("[LOCUS] Status OK");
    printLocusStatusDetails();
  } else {
    Serial.println("[LOCUS] Failed to read status");
  }

  drainPendingGpsOutput();
  Serial.println("[LOCUS] Requesting full dump...");
  GPS.sendCommand("$PMTK622,1*29");
  Serial.println("[LOCUS] Waiting for dump data...");

  delay(500);
}

void loop() {
  static unsigned long lastDataTime = millis();

  char c = GPS.read();

  if (c) {
    Serial.print(c);
    lastDataTime = millis();
  }

  // If no data for a while, assume dump is complete
  if (millis() - lastDataTime > LOCUS_DUMP_TIMEOUT) {
    Serial.println("\n[LOCUS] Dump complete (timeout reached)");

    Serial.println("[LOCUS] Stopping logger...");
    GPS.LOCUS_StopLogger();

    Serial.println("[DONE] Test complete. Halting.");
    while (true) delay(1000);
  }
}
