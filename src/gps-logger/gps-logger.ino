#include <Wire.h>
#include <Adafruit_GPS.h>
#include <esp_partition.h>
#include <esp_err.h>

// Connect to the GPS on the StemmaQT I2C port
Adafruit_GPS GPS(&Wire1);

// Set GPSECHO to 'false' to turn off echoing the GPS data to the Serial console
// Set to 'true' if you want to debug and listen to the raw GPS sentences
#define GPSECHO false

#define LOG_PARTITION_MAGIC 0x4750534CUL
#define LOG_PARTITION_VERSION 1
#define SERIAL_COMMAND_BUFFER_SIZE 32
#define SERIAL_STARTUP_WAIT_MS 3000

struct __attribute__((packed)) LogHeader {
  uint32_t magic;
  uint16_t version;
  uint16_t recordSize;
};

struct __attribute__((packed)) LogRecord {
  uint32_t timestamp;
  int32_t latitude;
  int32_t longitude;
};

static_assert(sizeof(LogRecord) == 12, "LogRecord must stay compact");

uint32_t timer = millis();
const esp_partition_t *logPartition = nullptr;
size_t nextWriteOffset = sizeof(LogHeader);
uint32_t lastLoggedTimestamp = 0;
bool loggingEnabled = true;
char commandBuffer[SERIAL_COMMAND_BUFFER_SIZE];
size_t commandLength = 0;

bool isLeapYear(uint16_t year) {
  return ((year % 4 == 0) && (year % 100 != 0)) || (year % 400 == 0);
}

uint32_t gpsDateTimeToUnixSeconds() {
  if (GPS.year == 0 || GPS.month == 0 || GPS.day == 0) {
    return 0;
  }

  static const uint16_t daysBeforeMonth[] = {
      0,  31, 59, 90, 120, 151,
      181, 212, 243, 273, 304, 334};

  uint16_t fullYear = 2000 + GPS.year;
  uint32_t days = 0;

  for (uint16_t year = 1970; year < fullYear; year++) {
    days += isLeapYear(year) ? 366 : 365;
  }

  days += daysBeforeMonth[GPS.month - 1];
  if (GPS.month > 2 && isLeapYear(fullYear)) {
    days += 1;
  }
  days += GPS.day - 1;

  return (((days * 24UL) + GPS.hour) * 60UL + GPS.minute) * 60UL + GPS.seconds;
}

bool recordIsEmpty(const LogRecord &record) {
  const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&record);
  for (size_t i = 0; i < sizeof(LogRecord); i++) {
    if (bytes[i] != 0xFF) {
      return false;
    }
  }
  return true;
}

bool eraseAndInitializeLogPartition() {
  LogHeader header = {LOG_PARTITION_MAGIC, LOG_PARTITION_VERSION,
                      sizeof(LogRecord)};

  Serial.println("[FLASH] Initializing log partition");

  esp_err_t err = esp_partition_erase_range(logPartition, 0, logPartition->size);
  if (err != ESP_OK) {
    Serial.printf("[FLASH] Erase failed: %s\n", esp_err_to_name(err));
    return false;
  }

  err = esp_partition_write(logPartition, 0, &header, sizeof(header));
  if (err != ESP_OK) {
    Serial.printf("[FLASH] Header write failed: %s\n", esp_err_to_name(err));
    return false;
  }

  nextWriteOffset = sizeof(LogHeader);
  return true;
}

bool scanForNextWriteOffset() {
  LogHeader header;
  esp_err_t err = esp_partition_read(logPartition, 0, &header, sizeof(header));
  if (err != ESP_OK) {
    Serial.printf("[FLASH] Header read failed: %s\n", esp_err_to_name(err));
    return false;
  }

  if (header.magic != LOG_PARTITION_MAGIC ||
      header.version != LOG_PARTITION_VERSION ||
      header.recordSize != sizeof(LogRecord)) {
    return eraseAndInitializeLogPartition();
  }

  nextWriteOffset = sizeof(LogHeader);

  while (nextWriteOffset + sizeof(LogRecord) <= logPartition->size) {
    LogRecord record;
    err = esp_partition_read(logPartition, nextWriteOffset, &record, sizeof(record));
    if (err != ESP_OK) {
      Serial.printf("[FLASH] Record scan failed at %u: %s\n",
                    (unsigned)nextWriteOffset, esp_err_to_name(err));
      return false;
    }

    if (recordIsEmpty(record)) {
      return true;
    }

    nextWriteOffset += sizeof(LogRecord);
  }

  Serial.println("[FLASH] Log partition is full");
  return false;
}

bool initLogStorage() {
  logPartition = esp_partition_find_first(
      ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, nullptr);

  if (!logPartition) {
    logPartition = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_FAT, nullptr);
  }

  if (!logPartition) {
    Serial.println("[FLASH] No writable data partition found");
    return false;
  }

  Serial.printf("[FLASH] Using partition '%s' (%u bytes)\n",
                logPartition->label, (unsigned)logPartition->size);

  return scanForNextWriteOffset();
}

bool appendLogRecord() {
  if (!logPartition) {
    return false;
  }

  uint32_t timestamp = gpsDateTimeToUnixSeconds();
  if (timestamp == 0) {
    Serial.println("[FLASH] Skipping write: GPS time not ready");
    return false;
  }

  if (timestamp == lastLoggedTimestamp) {
    return true;
  }

  if (nextWriteOffset + sizeof(LogRecord) > logPartition->size) {
    Serial.println("[FLASH] Skipping write: partition full");
    return false;
  }

  LogRecord record = {
      timestamp,
      GPS.latitude_fixed,
      GPS.longitude_fixed,
  };

  esp_err_t err =
      esp_partition_write(logPartition, nextWriteOffset, &record, sizeof(record));
  if (err != ESP_OK) {
    Serial.printf("[FLASH] Write failed at %u: %s\n", (unsigned)nextWriteOffset,
                  esp_err_to_name(err));
    return false;
  }

  lastLoggedTimestamp = timestamp;
  nextWriteOffset += sizeof(LogRecord);

  Serial.printf("[FLASH] Wrote record ts=%lu lat=%ld lon=%ld at offset %u\n",
                (unsigned long)record.timestamp, (long)record.latitude,
                (long)record.longitude, (unsigned)(nextWriteOffset - sizeof(record)));
  return true;
}

size_t getLoggedRecordCount() {
  if (nextWriteOffset < sizeof(LogHeader)) {
    return 0;
  }

  return (nextWriteOffset - sizeof(LogHeader)) / sizeof(LogRecord);
}

void printUsageStats() {
  if (!logPartition) {
    Serial.println("[FLASH] Storage not initialized");
    return;
  }

  size_t dataCapacityBytes = logPartition->size - sizeof(LogHeader);
  size_t usedDataBytes = nextWriteOffset - sizeof(LogHeader);
  size_t totalRecordCapacity = dataCapacityBytes / sizeof(LogRecord);
  size_t usedRecordCount = getLoggedRecordCount();
  uint32_t usedPercent = dataCapacityBytes == 0
                             ? 0
                             : (uint32_t)((usedDataBytes * 100ULL) / dataCapacityBytes);

  Serial.println("[FLASH] Usage");
  Serial.printf("  Partition: %s\n", logPartition->label);
  Serial.printf("  Record size: %u bytes\n", (unsigned)sizeof(LogRecord));
  Serial.printf("  Records used: %u / %u\n", (unsigned)usedRecordCount,
                (unsigned)totalRecordCapacity);
  Serial.printf("  Data bytes used: %u / %u (%lu%%)\n", (unsigned)usedDataBytes,
                (unsigned)dataCapacityBytes, (unsigned long)usedPercent);
}

void printAllLogs() {
  if (!logPartition) {
    Serial.println("[FLASH] Storage not initialized");
    return;
  }

  size_t recordCount = getLoggedRecordCount();
  Serial.printf("[FLASH] Dumping %u record(s)\n", (unsigned)recordCount);

  for (size_t i = 0; i < recordCount; i++) {
    size_t offset = sizeof(LogHeader) + (i * sizeof(LogRecord));
    LogRecord record;
    esp_err_t err = esp_partition_read(logPartition, offset, &record, sizeof(record));
    if (err != ESP_OK) {
      Serial.printf("[FLASH] Read failed at offset %u: %s\n", (unsigned)offset,
                    esp_err_to_name(err));
      return;
    }

    Serial.printf("%u,%lu,%ld,%ld\n", (unsigned)i, (unsigned long)record.timestamp,
                  (long)record.latitude, (long)record.longitude);
  }
}

void wipeLogs() {
  if (!logPartition) {
    Serial.println("[FLASH] Storage not initialized");
    return;
  }

  if (!eraseAndInitializeLogPartition()) {
    Serial.println("[FLASH] Wipe failed");
    return;
  }

  lastLoggedTimestamp = 0;
  Serial.println("[FLASH] Log storage wiped");
}

void printCommandHelp() {
  Serial.println("[CMD] Available commands:");
  Serial.println("  stop  - stop writing new log records");
  Serial.println("  dump  - print all stored log records");
  Serial.println("  usage - print log storage usage");
  Serial.println("  wipe  - erase all stored log records");
}

void handleCommand(const char *command) {
  if (strcmp(command, "stop") == 0) {
    loggingEnabled = false;
    Serial.println("[CMD] Logging stopped");
    return;
  }

  if (strcmp(command, "dump") == 0) {
    printAllLogs();
    return;
  }

  if (strcmp(command, "usage") == 0) {
    printUsageStats();
    return;
  }

  if (strcmp(command, "wipe") == 0) {
    wipeLogs();
    return;
  }

  if (strcmp(command, "help") == 0) {
    printCommandHelp();
    return;
  }

  Serial.printf("[CMD] Unknown command: %s\n", command);
  printCommandHelp();
}

void processSerialCommands() {
  while (Serial.available()) {
    char c = (char)Serial.read();

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      commandBuffer[commandLength] = '\0';
      if (commandLength > 0) {
        handleCommand(commandBuffer);
      }
      commandLength = 0;
      continue;
    }

    if (commandLength + 1 < SERIAL_COMMAND_BUFFER_SIZE) {
      commandBuffer[commandLength++] = c;
    } else {
      commandLength = 0;
      Serial.println("[CMD] Command too long");
    }
  }
}

void setup()
{
  Serial.begin(115200);
  unsigned long serialStart = millis();
  while (!Serial && millis() - serialStart < SERIAL_STARTUP_WAIT_MS) {
    delay(10);
  }
  delay(250);
  Serial.println();
  Serial.println("=== GPS Flash Logger ===");
  Serial.println("[BOOT] Serial ready");

  // connect at 115200 so we can read the GPS fast enough and echo without dropping chars
  // also spit it out
  Wire1.begin();
  Serial.println("[BOOT] Wire1 initialized");

  // 9600 NMEA is the default baud rate for Adafruit MTK GPS's- some use 4800
  if (!GPS.begin(0x10)) {  // The I2C address to use is 0x10
    Serial.println("[GPS] Failed to initialize");
    while (true) delay(1000);
  }
  Serial.println("[GPS] Initialized");

  if (!initLogStorage()) {
    Serial.println("[FLASH] Failed to initialize storage");
    while (true) delay(1000);
  }
  Serial.println("[FLASH] Storage ready");

  // uncomment this line to turn on RMC (recommended minimum) and GGA (fix data) including altitude
  GPS.sendCommand(PMTK_SET_NMEA_OUTPUT_RMCGGA);
  // Set the update rate
  GPS.sendCommand(PMTK_SET_NMEA_UPDATE_1HZ); // 1 Hz update rate
  // For the parsing code to work nicely and have time to sort thru the data, and
  // print it out we don't suggest using anything higher than 1 Hz

  // Request updates on antenna status, comment out to keep quiet
  GPS.sendCommand(PGCMD_ANTENNA);

  delay(1000);

  // Ask for firmware version
  GPS.println(PMTK_Q_RELEASE);
  printCommandHelp();
}

void loop() // run over and over again
{
  processSerialCommands();

  // read data from the GPS in the 'main loop'
  char c = GPS.read();
  // if you want to debug, this is a good time to do it!
  if (GPSECHO)
    if (c) Serial.print(c);
  // if a sentence is received, we can check the checksum, parse it...
  if (GPS.newNMEAreceived()) {
    // a tricky thing here is if we print the NMEA sentence, or data
    // we end up not listening and catching other sentences!
    // so be very wary if using OUTPUT_ALLDATA and trying to print out data
    if (!GPS.parse(GPS.lastNMEA())) // this also sets the newNMEAreceived() flag to false
      return; // we can fail to parse a sentence in which case we should just wait for another
  }

  // approximately every 2 seconds or so, print out the current stats
  if ((millis() - timer > 2000) && (loggingEnabled)) {
    timer = millis(); // reset the timer
    Serial.print("\nTime: ");
    Serial.println(GPS.milliseconds);
    Serial.print("Date: ");
    Serial.print(GPS.day, DEC); Serial.print('/');
    Serial.print(GPS.month, DEC); Serial.print("/20");
    Serial.println(GPS.year, DEC);
    Serial.print("Logging: "); Serial.println(loggingEnabled ? "ON" : "OFF");
    Serial.print("Fix: "); Serial.print((int)GPS.fix);
    Serial.print(" quality: "); Serial.println((int)GPS.fixquality);
    if (GPS.fix) {
      Serial.print("Location: ");
      Serial.print(GPS.latitude_fixed);
      Serial.print(", ");
      Serial.println(GPS.longitude_fixed);
      Serial.print("Speed (knots): "); Serial.println(GPS.speed);
      Serial.print("Altitude: "); Serial.println(GPS.altitude);
      Serial.print("Satellites: "); Serial.println((int)GPS.satellites);
      appendLogRecord();
    }

  }
}
