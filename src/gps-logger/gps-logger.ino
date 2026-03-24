#include <Wire.h>
#include <Adafruit_GPS.h>
#include <WiFi.h>
#include <esp_partition.h>
#include <esp_err.h>
#include <esp32-hal-bt.h>
#include <stddef.h>

// Connect to the GPS on the StemmaQT I2C port
Adafruit_GPS GPS(&Wire1);

// Set GPSECHO to 'false' to turn off echoing the GPS data to the Serial console
// Set to 'true' if you want to debug and listen to the raw GPS sentences
#define GPSECHO false

#define LOG_PARTITION_MAGIC 0x4750534CUL
#define LOG_PARTITION_VERSION 4
#define LOG_PARTITION_LABEL "gpslog"
#define LOG_RECORD_MAGIC 0xA55AU
#define GPS_I2C_SDA_PIN 41
#define GPS_I2C_SCL_PIN 40
#define GPS_INIT_RETRY_COUNT 5
#define GPS_INIT_RETRY_DELAY_MS 250
#define GPS_INIT_SETTLE_DELAY_MS 100
#define SERIAL_COMMAND_BUFFER_SIZE 32
#define SERIAL_STARTUP_WAIT_MS 3000
#define LOG_METADATA_FLAGS_HAS_LAST_RECORD 0x0001
#define LOG_ALTITUDE_UNAVAILABLE ((int16_t)-1)
#define LOG_DUMP_BATCH_RECORDS 16

struct __attribute__((packed)) LogHeader {
  uint32_t magic;
  uint16_t version;
  uint16_t headerSize;
  uint16_t recordSize;
  uint16_t metadataEntrySize;
  uint32_t dataStartOffset;
};

struct __attribute__((packed)) LogMetadataEntry {
  uint32_t sequence;
  uint32_t nextWriteOffset;
  uint32_t recordCount;
  uint32_t lastLoggedTimestamp;
  int32_t lastWrittenLatitude;
  int32_t lastWrittenLongitude;
  int16_t lastWrittenAltitude;
  uint16_t flags;
};

struct __attribute__((packed)) LogRecord {
  uint32_t timestamp;
  int32_t latitude;
  int32_t longitude;
  int16_t speed;
  int16_t altitude;
  uint16_t magic;
  uint16_t checksum;
};

static_assert(sizeof(LogHeader) == 16, "LogHeader layout changed");
static_assert(sizeof(LogMetadataEntry) == 28, "LogMetadataEntry layout changed");
static_assert(sizeof(LogRecord) == 20, "LogRecord layout changed");

const esp_partition_t *logPartition = nullptr;
uint32_t nextWriteOffset = 0;
uint32_t nextMetadataOffset = 0;
uint32_t recordCount = 0;
uint32_t lastMetadataSequence = 0;
uint32_t lastLoggedTimestamp = 0;
bool hasLastWrittenRecord = false;
int32_t lastWrittenLatitude = 0;
int32_t lastWrittenLongitude = 0;
int16_t lastWrittenAltitude = 0;

uint32_t pendingTimestamp = 0;
bool pendingHasRmc = false;
bool pendingHasGga = false;
bool pendingFix = false;
int32_t pendingLatitude = 0;
int32_t pendingLongitude = 0;
int16_t pendingSpeed = 0;
int16_t pendingAltitude = LOG_ALTITUDE_UNAVAILABLE;

bool loggingEnabled = true;
bool debugEnabled = false;
bool statusOutputEnabled = false;
bool bootComplete = false;
bool storageWritable = true;
char commandBuffer[SERIAL_COMMAND_BUFFER_SIZE];
size_t commandLength = 0;

bool isLeapYear(uint16_t year) {
  return ((year % 4 == 0) && (year % 100 != 0)) || (year % 400 == 0);
}

bool isErasedValue(const void *data, size_t size) {
  const uint8_t *bytes = reinterpret_cast<const uint8_t *>(data);
  for (size_t i = 0; i < size; i++) {
    if (bytes[i] != 0xFF) {
      return false;
    }
  }
  return true;
}

// Converts the GPS-provided UTC date/time fields into a compact Unix timestamp.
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
  return isErasedValue(&record, sizeof(record));
}

bool metadataEntryIsEmpty(const LogMetadataEntry &entry) {
  return isErasedValue(&entry, sizeof(entry));
}

uint16_t computeRecordChecksum(const LogRecord &record) {
  const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&record);
  uint16_t checksum = 0;

  for (size_t i = 0; i < offsetof(LogRecord, checksum); i++) {
    checksum = (uint16_t)((checksum << 5) | (checksum >> 11));
    checksum ^= bytes[i];
  }

  return checksum;
}

bool recordHasValidIntegrity(const LogRecord &record) {
  return record.magic == LOG_RECORD_MAGIC &&
         record.checksum == computeRecordChecksum(record);
}

void resetLastWrittenState() {
  hasLastWrittenRecord = false;
  lastLoggedTimestamp = 0;
  lastWrittenLatitude = 0;
  lastWrittenLongitude = 0;
  lastWrittenAltitude = 0;
}

void resetPendingRecord() {
  pendingTimestamp = 0;
  pendingHasRmc = false;
  pendingHasGga = false;
  pendingFix = false;
  pendingLatitude = 0;
  pendingLongitude = 0;
  pendingSpeed = 0;
  pendingAltitude = LOG_ALTITUDE_UNAVAILABLE;
}

void setStorageWritable(bool writable) {
  storageWritable = writable;
  if (!writable) {
    loggingEnabled = false;
    resetPendingRecord();
  }
}

bool shouldPrintRuntimeOutput() {
  return !bootComplete || debugEnabled;
}

// Shuts down Wi-Fi and Bluetooth so the logger isn't paying radio power costs
// for features it never uses.
void disableRadios() {
  bool wifiDisabled = WiFi.mode(WIFI_OFF);
  bool btDisabled = btStop();

  Serial.printf("[POWER] Wi-Fi %s\n", wifiDisabled ? "disabled" : "disable skipped");
  Serial.printf("[POWER] Bluetooth %s\n",
                btDisabled ? "disabled" : "disable skipped");
}

void restartWithError(const char *message) {
  Serial.println(message);
  Serial.println("[BOOT] Restarting...");
  Serial.flush();
  delay(1000);
  ESP.restart();
}

// Retries GPS startup because the module can stay powered across ESP32 resets,
// which occasionally leaves the I2C side needing a fresh bring-up.
bool initializeGpsModule() {
  for (int attempt = 1; attempt <= GPS_INIT_RETRY_COUNT; attempt++) {
    Wire1.end();
    delay(GPS_INIT_SETTLE_DELAY_MS);
    Wire1.begin(GPS_I2C_SDA_PIN, GPS_I2C_SCL_PIN);
    delay(GPS_INIT_SETTLE_DELAY_MS);

    if (GPS.begin(0x10)) {
      return true;
    }

    Serial.printf("[GPS] Init attempt %d/%d failed\n", attempt,
                  GPS_INIT_RETRY_COUNT);
    delay(GPS_INIT_RETRY_DELAY_MS);
  }

  return false;
}

// Seeds the in-memory dedupe state from the most recently stored record.
void cacheLastWrittenRecord(const LogRecord &record) {
  hasLastWrittenRecord = true;
  lastLoggedTimestamp = record.timestamp;
  lastWrittenLatitude = record.latitude;
  lastWrittenLongitude = record.longitude;
  lastWrittenAltitude = record.altitude;
}

LogRecord buildLogRecord(uint32_t timestamp, int32_t latitude, int32_t longitude,
                         int16_t speed, int16_t altitude) {
  LogRecord record = {
      timestamp,
      latitude,
      longitude,
      speed,
      altitude,
      LOG_RECORD_MAGIC,
      0,
  };
  record.checksum = computeRecordChecksum(record);
  return record;
}

LogHeader buildLogHeader() {
  LogHeader header = {
      LOG_PARTITION_MAGIC,
      LOG_PARTITION_VERSION,
      sizeof(LogHeader),
      sizeof(LogRecord),
      sizeof(LogMetadataEntry),
      logPartition->erase_size,
  };
  return header;
}

uint32_t getDataStartOffset() {
  return buildLogHeader().dataStartOffset;
}

LogMetadataEntry buildMetadataEntry() {
  LogMetadataEntry entry = {
      lastMetadataSequence + 1,
      nextWriteOffset,
      recordCount,
      lastLoggedTimestamp,
      lastWrittenLatitude,
      lastWrittenLongitude,
      lastWrittenAltitude,
      hasLastWrittenRecord ? LOG_METADATA_FLAGS_HAS_LAST_RECORD : 0,
  };
  return entry;
}

void loadMetadataEntry(const LogMetadataEntry &entry) {
  lastMetadataSequence = entry.sequence;
  nextWriteOffset = entry.nextWriteOffset;
  recordCount = entry.recordCount;
  lastLoggedTimestamp = entry.lastLoggedTimestamp;
  hasLastWrittenRecord = (entry.flags & LOG_METADATA_FLAGS_HAS_LAST_RECORD) != 0;
  if (hasLastWrittenRecord) {
    lastWrittenLatitude = entry.lastWrittenLatitude;
    lastWrittenLongitude = entry.lastWrittenLongitude;
    lastWrittenAltitude = entry.lastWrittenAltitude;
  } else {
    lastWrittenLatitude = 0;
    lastWrittenLongitude = 0;
    lastWrittenAltitude = 0;
  }
}

bool headerMatchesCurrentLayout(const LogHeader &header) {
  return header.magic == LOG_PARTITION_MAGIC &&
         header.version == LOG_PARTITION_VERSION &&
         header.headerSize == sizeof(LogHeader) &&
         header.recordSize == sizeof(LogRecord) &&
         header.metadataEntrySize == sizeof(LogMetadataEntry) &&
         header.dataStartOffset == logPartition->erase_size;
}

void enterReadOnlyStorageMode(const char *reason) {
  Serial.printf("[FLASH] %s\n", reason);
  Serial.println("[FLASH] Preserving stored data and switching logging to read-only mode");
  setStorageWritable(false);
}

bool isCurrentSentence(const char *sentenceId) {
  return strcmp(GPS.thisSentence, sentenceId) == 0;
}

bool writePartitionHeader(const LogHeader &header) {
  esp_err_t err = esp_partition_write(logPartition, 0, &header, sizeof(header));
  if (err != ESP_OK) {
    if (shouldPrintRuntimeOutput()) {
      Serial.printf("[FLASH] Header write failed: %s\n", esp_err_to_name(err));
    }
    return false;
  }
  return true;
}

// Persists resume metadata in the reserved first erase sector so boot can
// restore the write pointer without scanning the full log.
bool writeMetadataCheckpoint() {
  LogHeader header = buildLogHeader();
  LogMetadataEntry entry = buildMetadataEntry();

  if (nextMetadataOffset + sizeof(LogMetadataEntry) > header.dataStartOffset) {
    esp_err_t err = esp_partition_erase_range(logPartition, 0, header.dataStartOffset);
    if (err != ESP_OK) {
      if (shouldPrintRuntimeOutput()) {
        Serial.printf("[FLASH] Metadata erase failed: %s\n", esp_err_to_name(err));
      }
      return false;
    }

    if (!writePartitionHeader(header)) {
      return false;
    }

    nextMetadataOffset = sizeof(LogHeader);
  }

  esp_err_t err =
      esp_partition_write(logPartition, nextMetadataOffset, &entry, sizeof(entry));
  if (err != ESP_OK) {
    if (shouldPrintRuntimeOutput()) {
      Serial.printf("[FLASH] Metadata write failed: %s\n", esp_err_to_name(err));
    }
    return false;
  }

  lastMetadataSequence = entry.sequence;
  nextMetadataOffset += sizeof(LogMetadataEntry);
  return true;
}

// Erases the selected flash partition, writes the static header, and creates
// the first checkpoint entry for a fresh log.
bool eraseAndInitializeLogPartition() {
  LogHeader header = buildLogHeader();

  Serial.println("[FLASH] Initializing log partition");

  esp_err_t err = esp_partition_erase_range(logPartition, 0, logPartition->size);
  if (err != ESP_OK) {
    Serial.printf("[FLASH] Erase failed: %s\n", esp_err_to_name(err));
    return false;
  }

  if (!writePartitionHeader(header)) {
    return false;
  }

  nextWriteOffset = header.dataStartOffset;
  nextMetadataOffset = sizeof(LogHeader);
  recordCount = 0;
  lastMetadataSequence = 0;
  resetLastWrittenState();
  resetPendingRecord();
  setStorageWritable(true);

  return writeMetadataCheckpoint();
}

// Loads the latest stored checkpoint and then scans forward only from that
// point in case the last checkpoint update was missed.
bool loadResumeState(const LogHeader &header) {
  LogMetadataEntry latestEntry;
  bool foundEntry = false;

  nextMetadataOffset = sizeof(LogHeader);
  recordCount = 0;
  lastMetadataSequence = 0;
  resetLastWrittenState();

  while (nextMetadataOffset + sizeof(LogMetadataEntry) <= header.dataStartOffset) {
    LogMetadataEntry entry;
    esp_err_t err =
        esp_partition_read(logPartition, nextMetadataOffset, &entry, sizeof(entry));
    if (err != ESP_OK) {
      Serial.printf("[FLASH] Metadata read failed: %s\n", esp_err_to_name(err));
      return false;
    }

    if (metadataEntryIsEmpty(entry)) {
      break;
    }

    latestEntry = entry;
    foundEntry = true;
    nextMetadataOffset += sizeof(LogMetadataEntry);
  }

  if (!foundEntry) {
    return false;
  }

  loadMetadataEntry(latestEntry);

  if (nextWriteOffset < header.dataStartOffset ||
      nextWriteOffset > logPartition->size ||
      ((nextWriteOffset - header.dataStartOffset) % sizeof(LogRecord)) != 0) {
    return false;
  }

  while (nextWriteOffset + sizeof(LogRecord) <= logPartition->size) {
    LogRecord record;
    esp_err_t err = esp_partition_read(logPartition, nextWriteOffset, &record,
                                       sizeof(record));
    if (err != ESP_OK) {
      Serial.printf("[FLASH] Record scan failed at %u: %s\n",
                    (unsigned)nextWriteOffset, esp_err_to_name(err));
      return false;
    }

    if (recordIsEmpty(record)) {
      return true;
    }

    if (!recordHasValidIntegrity(record)) {
      Serial.printf("[FLASH] Invalid record encountered at %u while resuming\n",
                    (unsigned)nextWriteOffset);
      return false;
    }

    cacheLastWrittenRecord(record);
    recordCount++;
    nextWriteOffset += sizeof(LogRecord);
  }

  Serial.println("[FLASH] Log partition is full");
  return false;
}

// Rebuilds resume metadata by scanning the record area when the metadata blockqt py esp32
// is unreadable or inconsistent but the record format itself still matches.
bool rebuildResumeStateFromRecords(const LogHeader &header) {
  Serial.println("[FLASH] Rebuilding resume metadata from stored records");

  nextWriteOffset = header.dataStartOffset;
  nextMetadataOffset = sizeof(LogHeader);
  recordCount = 0;
  lastMetadataSequence = 0;
  resetLastWrittenState();

  while (nextWriteOffset + sizeof(LogRecord) <= logPartition->size) {
    LogRecord record;
    esp_err_t err = esp_partition_read(logPartition, nextWriteOffset, &record,
                                       sizeof(record));
    if (err != ESP_OK) {
      Serial.printf("[FLASH] Record rebuild scan failed at %u: %s\n",
                    (unsigned)nextWriteOffset, esp_err_to_name(err));
      return false;
    }

    if (recordIsEmpty(record)) {
      return writeMetadataCheckpoint();
    }

    if (!recordHasValidIntegrity(record)) {
      Serial.printf("[FLASH] Invalid record encountered at %u while rebuilding metadata\n",
                    (unsigned)nextWriteOffset);
      return false;
    }

    cacheLastWrittenRecord(record);
    recordCount++;
    nextWriteOffset += sizeof(LogRecord);
  }

  if (nextWriteOffset == logPartition->size) {
    return writeMetadataCheckpoint();
  }

  Serial.println("[FLASH] Record area is not aligned to whole records");
  return false;
}

bool partitionSubtypeCanHoldLogs(esp_partition_subtype_t subtype) {
  return subtype == ESP_PARTITION_SUBTYPE_DATA_SPIFFS ||
         subtype == ESP_PARTITION_SUBTYPE_DATA_FAT;
}

bool partitionLooksLikeExistingLog(const esp_partition_t *partition) {
  if (!partition || !partitionSubtypeCanHoldLogs(partition->subtype)) {
    return false;
  }

  LogHeader header;
  esp_err_t err = esp_partition_read(partition, 0, &header, sizeof(header));
  return err == ESP_OK && header.magic == LOG_PARTITION_MAGIC;
}

const esp_partition_t *findLegacyLogPartition() {
  esp_partition_iterator_t it =
      esp_partition_find(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, nullptr);

  while (it) {
    const esp_partition_t *partition = esp_partition_get(it);
    if (partitionLooksLikeExistingLog(partition)) {
      esp_partition_iterator_release(it);
      return partition;
    }
    it = esp_partition_next(it);
  }

  return nullptr;
}

// Selects the dedicated log partition and restores the logger state from the
// custom header/checkpoint area.
bool initLogStorage() {
  logPartition = esp_partition_find_first(
      ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, LOG_PARTITION_LABEL);

  if (!logPartition) {
    logPartition = findLegacyLogPartition();
    if (logPartition) {
      Serial.printf("[FLASH] Using legacy unlabeled partition '%s'\n",
                    logPartition->label);
    }
  }

  if (!logPartition) {
    Serial.printf("[FLASH] No '%s' log partition found\n", LOG_PARTITION_LABEL);
    return false;
  }

  if (logPartition->size <= logPartition->erase_size + sizeof(LogRecord)) {
    Serial.println("[FLASH] Partition is too small for logging");
    return false;
  }

  Serial.printf("[FLASH] Using partition '%s' (%u bytes)\n",
                logPartition->label, (unsigned)logPartition->size);

  LogHeader header;
  esp_err_t err = esp_partition_read(logPartition, 0, &header, sizeof(header));
  if (err != ESP_OK) {
    Serial.printf("[FLASH] Header read failed: %s\n", esp_err_to_name(err));
    Serial.println("[FLASH] Falling back to a fresh log state");
    return eraseAndInitializeLogPartition();
  }

  if (!headerMatchesCurrentLayout(header)) {
    return eraseAndInitializeLogPartition();
  }

  if (!loadResumeState(header)) {
    Serial.println("[FLASH] Resume state invalid; attempting metadata rebuild");
    if (rebuildResumeStateFromRecords(header)) {
      return true;
    }

    enterReadOnlyStorageMode("Metadata rebuild failed");
    return true;
  }

  return true;
}

// Appends one binary GPS record and immediately checkpoints the resume state.
bool appendLogRecord(const LogRecord &record) {
  if (!logPartition || !storageWritable || record.timestamp == 0) {
    return false;
  }

  if (record.timestamp == lastLoggedTimestamp) {
    return true;
  }

  if (nextWriteOffset + sizeof(LogRecord) > logPartition->size) {
    if (shouldPrintRuntimeOutput()) {
      Serial.println("[FLASH] Skipping write: partition full");
    }
    return false;
  }

  if (!debugEnabled && hasLastWrittenRecord && record.speed == 0 &&
      record.latitude == lastWrittenLatitude &&
      record.longitude == lastWrittenLongitude &&
      record.altitude == lastWrittenAltitude) {
    return false;
  }

  LogRecord storedRecord = record;
  storedRecord.magic = LOG_RECORD_MAGIC;
  storedRecord.checksum = computeRecordChecksum(storedRecord);

  esp_err_t err =
      esp_partition_write(logPartition, nextWriteOffset, &storedRecord, sizeof(storedRecord));
  if (err != ESP_OK) {
    if (shouldPrintRuntimeOutput()) {
      Serial.printf("[FLASH] Write failed at %u: %s\n", (unsigned)nextWriteOffset,
                    esp_err_to_name(err));
    }
    return false;
  }

  cacheLastWrittenRecord(storedRecord);
  recordCount++;
  nextWriteOffset += sizeof(storedRecord);

  if (!writeMetadataCheckpoint()) {
    enterReadOnlyStorageMode("Metadata checkpoint write failed");
    return false;
  }

  if (shouldPrintRuntimeOutput()) {
    Serial.printf("[FLASH] Wrote record ts=%lu lat=%ld lon=%ld speed=%d alt=%d at offset %u\n",
                  (unsigned long)storedRecord.timestamp, (long)storedRecord.latitude,
                  (long)storedRecord.longitude, (int)storedRecord.speed,
                  (int)storedRecord.altitude,
                  (unsigned)(nextWriteOffset - sizeof(storedRecord)));
  }
  return true;
}

// Finalizes the pending RMC/GGA state into a single stored record.
void finalizePendingRecord() {
  if (!pendingHasRmc) {
    return;
  }

  if (loggingEnabled && pendingFix) {
    appendLogRecord(buildLogRecord(
        pendingTimestamp,
        pendingLatitude,
        pendingLongitude,
        pendingSpeed,
        pendingHasGga ? pendingAltitude : LOG_ALTITUDE_UNAVAILABLE));
  }

  resetPendingRecord();
}

// Reports how much of the raw logging partition has been consumed.
void printUsageStats() {
  if (!logPartition) {
    Serial.println("[FLASH] Storage not initialized");
    return;
  }

  uint32_t dataCapacityBytes = logPartition->size - getDataStartOffset();
  uint32_t usedDataBytes = recordCount * sizeof(LogRecord);
  uint32_t totalRecordCapacity = dataCapacityBytes / sizeof(LogRecord);
  uint32_t usedPercent = dataCapacityBytes == 0
                             ? 0
                             : (uint32_t)((usedDataBytes * 100ULL) / dataCapacityBytes);

  Serial.println("[FLASH] Usage");
  Serial.printf("  Partition: %s\n", logPartition->label);
  Serial.printf("  Record size: %u bytes\n", (unsigned)sizeof(LogRecord));
  Serial.printf("  Mode: %s\n", storageWritable ? "read-write" : "read-only");
  Serial.printf("  Records used: %u / %u\n", (unsigned)recordCount,
                (unsigned)totalRecordCapacity);
  Serial.printf("  Data bytes used: %u / %u (%lu%%)\n", (unsigned)usedDataBytes,
                (unsigned)dataCapacityBytes, (unsigned long)usedPercent);
}

// Streams the stored records to serial as CSV and converts raw fixed-point
// fields back into human-readable decimal values.
void printAllLogs() {
  if (!logPartition) {
    Serial.println("[FLASH] Storage not initialized");
    return;
  }

  Serial.printf("[FLASH] Dumping %u record(s)\n", (unsigned)recordCount);
  Serial.println("index,timestamp,latitude,longitude,speed,altitude");

  LogRecord batch[LOG_DUMP_BATCH_RECORDS];

  for (uint32_t baseIndex = 0; baseIndex < recordCount; baseIndex += LOG_DUMP_BATCH_RECORDS) {
    uint32_t remaining = recordCount - baseIndex;
    uint32_t batchCount =
        remaining < LOG_DUMP_BATCH_RECORDS ? remaining : LOG_DUMP_BATCH_RECORDS;
    uint32_t offset = getDataStartOffset() + (baseIndex * sizeof(LogRecord));
    uint32_t bytesToRead = batchCount * sizeof(LogRecord);

    esp_err_t err = esp_partition_read(logPartition, offset, batch, bytesToRead);
    if (err != ESP_OK) {
      Serial.printf("[FLASH] Read failed at offset %u: %s\n", (unsigned)offset,
                    esp_err_to_name(err));
      return;
    }

    for (uint32_t i = 0; i < batchCount; i++) {
      const LogRecord &record = batch[i];
      if (!recordHasValidIntegrity(record)) {
        Serial.printf("[FLASH] Invalid record encountered during dump at index %lu\n",
                      (unsigned long)(baseIndex + i));
        return;
      }

      double latitude = (double)record.latitude / 10000000.0;
      double longitude = (double)record.longitude / 10000000.0;
      double speed = (double)record.speed / 100.0;
      char altitudeText[16];

      if (record.altitude == LOG_ALTITUDE_UNAVAILABLE) {
        snprintf(altitudeText, sizeof(altitudeText), "nan");
      } else {
        snprintf(altitudeText, sizeof(altitudeText), "%.1f",
                 (double)record.altitude / 10.0);
      }

      Serial.printf("%lu,%lu,%.7f,%.7f,%.2f,%s\n",
                    (unsigned long)(baseIndex + i),
                    (unsigned long)record.timestamp,
                    latitude,
                    longitude,
                    speed,
                    altitudeText);
    }
  }
}

// Clears all stored records and recreates the metadata area from scratch.
void wipeLogs() {
  if (!logPartition) {
    Serial.println("[FLASH] Storage not initialized");
    return;
  }

  if (!eraseAndInitializeLogPartition()) {
    Serial.println("[FLASH] Wipe failed");
    return;
  }

  loggingEnabled = true;
  Serial.println("[FLASH] Log storage wiped");
}

// Prints the supported serial console commands.
void printCommandHelp() {
  Serial.println("[CMD] Available commands:");
  Serial.println("  start     - resume writing new log records");
  Serial.println("  stop      - stop writing new log records");
  Serial.println("  dump      - print all stored log records");
  Serial.println("  usage     - print log storage usage");
  Serial.println("  wipe      - erase all stored log records");
  Serial.println("  debug-on  - enable debug mode");
  Serial.println("  debug-off - disable debug mode");
  Serial.println("  status-on - print GPS status on each parsed update");
  Serial.println("  status-off - stop printing GPS status updates");
  Serial.println("  help      - print this command list");
}

// Executes a single newline-delimited serial command.
void handleCommand(const char *command) {
  if (strcmp(command, "start") == 0) {
    if (!storageWritable) {
      Serial.println("[CMD] Logging unavailable: storage is in read-only recovery mode");
      return;
    }
    loggingEnabled = true;
    Serial.println("[CMD] Logging started");
    return;
  }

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

  if (strcmp(command, "debug-on") == 0) {
    debugEnabled = true;
    Serial.println("[CMD] Debug output enabled");
    return;
  }

  if (strcmp(command, "debug-off") == 0) {
    debugEnabled = false;
    Serial.println("[CMD] Debug output disabled");
    return;
  }

  if (strcmp(command, "status-on") == 0) {
    statusOutputEnabled = true;
    Serial.println("[CMD] GPS status output enabled");
    return;
  }

  if (strcmp(command, "status-off") == 0) {
    statusOutputEnabled = false;
    Serial.println("[CMD] GPS status output disabled");
    return;
  }

  if (strcmp(command, "help") == 0) {
    printCommandHelp();
    return;
  }

  Serial.printf("[CMD] Unknown command: %s\n", command);
  printCommandHelp();
}

// Collects characters from the serial console and dispatches complete commands.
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

// Initializes USB serial, GPS over I2C, and the raw flash storage area.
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

  disableRadios();

  if (!initializeGpsModule()) {
    restartWithError("[GPS] Failed to initialize GPS module");
  }
  Serial.println("[BOOT] Wire1 initialized");
  Serial.println("[GPS] Initialized");

  if (!initLogStorage()) {
    restartWithError("[FLASH] Failed to initialize storage");
  }
  Serial.println("[FLASH] Storage ready");

  GPS.sendCommand(PMTK_SET_NMEA_OUTPUT_RMCGGA);
  GPS.sendCommand(PMTK_SET_NMEA_UPDATE_200_MILLIHERTZ); // 0.2 Hz update rate
  GPS.sendCommand(PGCMD_ANTENNA);

  delay(1000);

  GPS.println(PMTK_Q_RELEASE);
  printCommandHelp();
  bootComplete = true;
}

// Prints a periodic human-readable GPS status summary when debug output is on.
void printGpsStatus() {
  Serial.print("\nTime: ");
  Serial.println(gpsDateTimeToUnixSeconds());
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
  }
}

void startPendingRecordFromRmc(uint32_t timestamp) {
  pendingTimestamp = timestamp;
  pendingHasRmc = true;
  pendingFix = GPS.fix;
  pendingLatitude = GPS.latitude_fixed;
  pendingLongitude = GPS.longitude_fixed;
  pendingSpeed = (int16_t)(GPS.speed * 100.0f);
}

void attachPendingAltitudeFromGga(uint32_t timestamp) {
  pendingTimestamp = timestamp;
  pendingHasGga = true;
  pendingAltitude = (int16_t)(GPS.altitude * 10.0f);
}

// Tracks sentence arrivals so one record is produced from RMC data, with GGA
// altitude attached when available and a 0xFFFF altitude sentinel otherwise.
void updateLoggingStateFromSentence() {
  uint32_t timestamp = gpsDateTimeToUnixSeconds();
  if (timestamp == 0) {
    return;
  }

  if (pendingHasRmc && timestamp != pendingTimestamp) {
    finalizePendingRecord();
  }

  if (!pendingHasRmc && !pendingHasGga) {
    pendingTimestamp = timestamp;
  } else if (timestamp != pendingTimestamp) {
    resetPendingRecord();
    pendingTimestamp = timestamp;
  }

  if (isCurrentSentence("RMC")) {
    startPendingRecordFromRmc(timestamp);
    if (statusOutputEnabled) {
      printGpsStatus();
    }

    if (pendingHasGga) {
      finalizePendingRecord();
    }
    return;
  }

  if (isCurrentSentence("GGA")) {
    attachPendingAltitudeFromGga(timestamp);

    if (pendingHasRmc) {
      finalizePendingRecord();
    }
  }
}

// Keeps GPS parsing responsive, handles serial commands, and appends a record
// whenever a fresh parsed GPS update with a fix is received.
void loop() // run over and over again
{
  processSerialCommands();

  char c = GPS.read();
  if (GPSECHO)
    if (c) Serial.print(c);

  if (GPS.newNMEAreceived()) {
    if (!GPS.parse(GPS.lastNMEA())) // this also sets the newNMEAreceived() flag to false
      return; // we can fail to parse a sentence in which case we should just wait for another

    updateLoggingStateFromSentence();
  } 
}
