#include <SPI.h>              // SPI communication (used by SD card)
#include <SdFat.h>            // High-performance SD card library
#include <TinyGPS++.h>        // GPS parsing library
#include <BluetoothSerial.h>  // ESP32 Bluetooth Classic
#include <esp_sleep.h>        // Deep sleep support

// -------------------- DEBUG --------------------
#define DEBUG 1

#if DEBUG
  #define DBG(msg)           Serial.println(msg)
  #define DBG_F(fmt, ...)    Serial.printf("[%6lus] " fmt "\n", millis()/1000, ##__VA_ARGS__)
#else
  #define DBG(msg)
  #define DBG_F(fmt, ...)
#endif

// -------------------- PIN DEFINITIONS --------------------
#define GPS_RX_PIN 16
#define GPS_TX_PIN 17
#define SD_CS_PIN 5
#define BUTTON_PIN 4
#define LED_GPS_PIN 32
#define LED_BT_PIN 33
#define LED_ERROR_PIN 25

// Communication settings
#define GPS_BAUD 9600
#define BT_INACTIVITY_TIMEOUT 300000UL

// FreeRTOS queue size
#define QUEUE_SIZE 300

// Minimum free clusters before deleting oldest file
#define SD_MIN_FREE_CLUSTERS 200

// How often to check SD free space (every N records)
#define SD_SPACE_CHECK_INTERVAL 120
#define SD_FLUSH_INTERVAL 50

// Button debounce time in milliseconds
#define BUTTON_DEBOUNCE_MS 300

// Bluetooth file transfer chunk size (bytes)
#define BT_UPLOAD_CHUNK_SIZE 512

// -------------------- GLOBAL OBJECTS --------------------
SdFat SD;
BluetoothSerial BT;
TinyGPSPlus gps;

QueueHandle_t gpsQueue;
TaskHandle_t  gpsTaskHandle = NULL;
FsFile logFile;
SemaphoreHandle_t logFileMutex;
SemaphoreHandle_t gpsMutex;

// -------------------- SYSTEM STATE FLAGS --------------------
volatile bool gpsConnected        = false;
volatile bool sdConnected         = false;
volatile bool isBTActive          = false;
volatile unsigned long btLastActivity = 0;

// -------------------- SHUTDOWN FLAG --------------------
volatile bool shutdownRequested   = false;
volatile unsigned long lastButtonPress = 0;

char activeLogFilename[32] = {0};
uint32_t recordCount = 0;

// -------------------- ERROR STATES --------------------
enum ErrorState { NO_ERROR, GPS_ERROR, SD_ERROR, BT_ERROR };
volatile ErrorState currentError = NO_ERROR;

// -------------------- GPS DATA STRUCT --------------------
struct GpsRecord {
  char dateTime[25];
  double lat, lon;
  float alt, speed, course;
  uint8_t sats;
  float hdop;
};

////////////////////////////////////////////////////////////////
// BUTTON ISR — debounced, sets shutdown flag
////////////////////////////////////////////////////////////////
void IRAM_ATTR onShutdownButton() {
  unsigned long now = millis();
  if (now - lastButtonPress > BUTTON_DEBOUNCE_MS) {
    lastButtonPress = now;
    shutdownRequested = true;
  }
}

////////////////////////////////////////////////////////////////
// CLEAN SHUTDOWN — flush/close SD, sleep indefinitely
// Call from any task when shutdownRequested is true
////////////////////////////////////////////////////////////////
void performShutdown() {
  DBG_F("[SHUTDOWN] Clean shutdown initiated...");

  // Prevent SD task from accepting more records
  sdConnected = false;

  // Flush and close the log file
  xSemaphoreTake(logFileMutex, portMAX_DELAY);
  if (logFile) {
    logFile.flush();
    logFile.close();
    DBG_F("[SHUTDOWN] Log file flushed and closed OK.");
  } else {
    DBG_F("[SHUTDOWN] No open log file to close.");
  }
  xSemaphoreGive(logFileMutex);

  // Turn off all LEDs
  digitalWrite(LED_GPS_PIN,   LOW);
  digitalWrite(LED_BT_PIN,    LOW);
  digitalWrite(LED_ERROR_PIN, LOW);

  // Triple-blink all LEDs to signal safe shutdown
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_GPS_PIN,   HIGH);
    digitalWrite(LED_ERROR_PIN, HIGH);
    vTaskDelay(pdMS_TO_TICKS(300));
    digitalWrite(LED_GPS_PIN,   LOW);
    digitalWrite(LED_ERROR_PIN, LOW);
    vTaskDelay(pdMS_TO_TICKS(300));
  }

  DBG_F("[SHUTDOWN] Entering deep sleep. Press BUTTON_PIN to wake.");
  Serial.flush();

  // Configure BUTTON_PIN (GPIO 4) as EXT0 wakeup source
  // FALLING edge (active LOW with INPUT_PULLUP) → wake on LOW (button pressed)
  esp_sleep_enable_ext0_wakeup((gpio_num_t)BUTTON_PIN, 0);

  esp_deep_sleep_start();
  // Execution never reaches here — ESP32 reboots on wake
}

////////////////////////////////////////////////////////////////
// SD CARD INITIALIZATION
////////////////////////////////////////////////////////////////
bool initSD() {
  DBG_F("[SD] Initializing SD card...");

  if (!SD.begin(SdSpiConfig(SD_CS_PIN, SHARED_SPI, SD_SCK_MHZ(2)))) {
    DBG_F("[SD] ERROR: Init failed. Check wiring and card format (must be FAT32).");
    currentError = SD_ERROR;
    return false;
  }

  uint32_t cardSizeMB = SD.card()->sectorCount() / 2048;
  uint32_t freeClusters = SD.freeClusterCount();
  DBG_F("[SD] Init OK. Card size: %lu MB | Free clusters: %lu", cardSizeMB, freeClusters);

  currentError = NO_ERROR;
  return true;
}

////////////////////////////////////////////////////////////////
// CREATE LOG FILE (ONE PER BOOT SESSION)
////////////////////////////////////////////////////////////////
bool createLogFile() {

  DBG_F("[SD] Creating log file...");

  xSemaphoreTake(gpsMutex, portMAX_DELAY);
  bool dateValid = gps.date.isValid();
  int yr  = gps.date.year();
  int mo  = gps.date.month();
  int dy  = gps.date.day();
  int hr  = gps.time.hour();
  int mn  = gps.time.minute();
  int sc  = gps.time.second();
  xSemaphoreGive(gpsMutex);

  if (!dateValid) {
    DBG_F("[SD] GPS date not valid yet — using fallback filename with boot counter.");
    uint32_t bootCount = 0;
    FsFile counterFile = SD.open("/bootcount.bin", O_RDWR | O_CREAT);
    if (counterFile) {
      counterFile.read(&bootCount, sizeof(bootCount));
      bootCount++;
      counterFile.rewind();
      counterFile.write(&bootCount, sizeof(bootCount));
      counterFile.close();
      DBG_F("[SD] Boot count: %lu", (unsigned long)bootCount);
    } else {
      DBG_F("[SD] WARNING: Could not open bootcount.bin");
    }
    snprintf(activeLogFilename, sizeof(activeLogFilename),
             "/LOG_UNKNOWN_%04lu.csv", (unsigned long)bootCount);
  } else {
    snprintf(activeLogFilename, sizeof(activeLogFilename),
             "/%04d%02d%02d_%02d%02d%02d.csv",
             yr, mo, dy, hr, mn, sc);
  }

  DBG_F("[SD] Log filename: %s", activeLogFilename);

  xSemaphoreTake(logFileMutex, portMAX_DELAY);
  logFile = SD.open(activeLogFilename, O_WRITE | O_CREAT | O_APPEND);
  bool ok = (bool)logFile;
  if (ok) {
    logFile.println("DateTime,Lat,Lon,Alt,Speed,Course,Sats,HDOP");
    logFile.flush();
  }
  xSemaphoreGive(logFileMutex);

  if (!ok) {
    DBG_F("[SD] ERROR: Failed to open log file for writing.");
    currentError = SD_ERROR;
    return false;
  }

  DBG_F("[SD] Log file created and header written OK.");
  return true;
}

////////////////////////////////////////////////////////////////
// DELETE OLDEST FILE IF SD SPACE IS LOW
////////////////////////////////////////////////////////////////
void manageSDSpace() {

  uint32_t freeClusters = SD.freeClusterCount();
  DBG_F("[SD] Space check — free clusters: %lu (min: %d)", freeClusters, SD_MIN_FREE_CLUSTERS);

  if (freeClusters > SD_MIN_FREE_CLUSTERS) {
    DBG_F("[SD] Space OK, no cleanup needed.");
    return;
  }

  DBG_F("[SD] WARNING: Low space! Scanning for oldest file to delete...");

  FsFile root;
  root.open("/");

  FsFile entry;
  uint32_t oldestTime = 0xFFFFFFFF;
  char oldestName[32] = {0};
  char entryName[32];

  while (entry.openNext(&root, O_RDONLY)) {
    if (!entry.isDir()) {
      entry.getName(entryName, sizeof(entryName));

      if (strcmp(entryName, activeLogFilename + 1) == 0) {
        DBG_F("[SD] Skipping active log file: %s", entryName);
        entry.close();
        continue;
      }

      uint16_t cDate, cTime;
      if (entry.getCreateDateTime(&cDate, &cTime)) {
        uint32_t createTime = ((uint32_t)cDate << 16) | cTime;
        DBG_F("[SD] Found file: %s (createTime: %lu)", entryName, (unsigned long)createTime);
        if (createTime < oldestTime) {
          oldestTime = createTime;
          strncpy(oldestName, entryName, sizeof(oldestName) - 1);
        }
      }
    }
    entry.close();
  }
  root.close();

  if (strlen(oldestName) > 0) {
    DBG_F("[SD] Deleting oldest file: %s", oldestName);
    if (SD.remove(oldestName)) {
      DBG_F("[SD] File deleted OK.");
    } else {
      DBG_F("[SD] ERROR: Failed to delete file.");
    }
  } else {
    DBG_F("[SD] No deletable files found.");
  }
}

////////////////////////////////////////////////////////////////
// GPS TASK
////////////////////////////////////////////////////////////////
void gpsTask(void *parameter) {

  DBG_F("[GPS] Task started.");

  GpsRecord record;
  uint32_t parsedSentences  = 0;
  uint32_t failedChecksums  = 0;
  bool firstFixLogged       = false;

  while (true) {

    // Check shutdown flag — GPS task defers actual shutdown to sdTask
    // but stops filling the queue
    if (shutdownRequested) {
      DBG_F("[GPS] Shutdown flag detected — GPS task suspending.");
      vTaskSuspend(NULL);
    }

    while (Serial2.available()) {
      gps.encode(Serial2.read());
    }

    // Periodically log raw GPS stats
    if (gps.passedChecksum() != parsedSentences || gps.failedChecksum() != failedChecksums) {
      parsedSentences = gps.passedChecksum();
      failedChecksums = gps.failedChecksum();
      DBG_F("[GPS] Sentences parsed: %lu | Failed checksums: %lu | Chars processed: %lu",
            (unsigned long)parsedSentences,
            (unsigned long)failedChecksums,
            (unsigned long)gps.charsProcessed());
    }

    xSemaphoreTake(gpsMutex, portMAX_DELAY);
    bool updated = gps.location.isUpdated();
    bool valid   = gps.location.isValid();

    if (updated) {
      gpsConnected = valid;

      if (!firstFixLogged && valid) {
        DBG_F("[GPS] *** First valid fix acquired! ***");
        firstFixLogged = true;
      }

      snprintf(record.dateTime, sizeof(record.dateTime),
               "%04d-%02d-%02d %02d:%02d:%02d",
               gps.date.year(),  gps.date.month(),  gps.date.day(),
               gps.time.hour(),  gps.time.minute(), gps.time.second());

      record.lat    = gps.location.lat();
      record.lon    = gps.location.lng();
      record.alt    = gps.altitude.meters();
      record.speed  = gps.speed.kmph();
      record.course = gps.course.deg();
      record.sats   = gps.satellites.value();
      record.hdop   = gps.hdop.hdop();

      DBG_F("[GPS] Fix | %s | Lat: %.6f | Lon: %.6f | Alt: %.1fm | Speed: %.1f km/h | Sats: %d | HDOP: %.2f",
            record.dateTime, record.lat, record.lon,
            record.alt, record.speed, record.sats, record.hdop);
    } else if (!valid) {
      static uint32_t noFixCounter = 0;
      noFixCounter++;
      if (noFixCounter % 25 == 0) {
        DBG_F("[GPS] Waiting for fix... chars received: %lu",
              (unsigned long)gps.charsProcessed());
      }
    }

    xSemaphoreGive(gpsMutex);

    if (updated) {
      UBaseType_t queueSpaces = uxQueueSpacesAvailable(gpsQueue);
      DBG_F("[GPS] Sending record to queue (spaces available: %u)", (unsigned)queueSpaces);

      if (xQueueSend(gpsQueue, &record, 0) != pdTRUE) {
        DBG_F("[GPS] WARNING: Queue full — record dropped! Consider increasing QUEUE_SIZE.");
      }
    }

    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

////////////////////////////////////////////////////////////////
// SD TASK
////////////////////////////////////////////////////////////////
void sdTask(void *parameter) {

  DBG_F("[SD] Task started.");

  GpsRecord record;
  uint32_t writeSuccessCount = 0;
  uint32_t writeFailCount    = 0;

  while (true) {

    // --- Shutdown check — highest priority ---
    if (shutdownRequested) {
      performShutdown();
      // Never returns — ESP32 enters deep sleep
    }

    if (xQueueReceive(gpsQueue, &record, pdMS_TO_TICKS(500))) {

      // Check shutdown again after unblocking from queue wait
      if (shutdownRequested) {
        performShutdown();
      }

      DBG_F("[SD] Record received from queue.");

      if (!sdConnected) {
        DBG_F("[SD] SD not connected — attempting init...");
        sdConnected = initSD();
        if (sdConnected) {
          DBG_F("[SD] SD init OK — creating log file...");
          if (!createLogFile()) {
            DBG_F("[SD] ERROR: Log file creation failed — will retry on next record.");
            sdConnected = false;
            continue;
          }
        } else {
          DBG_F("[SD] ERROR: SD init failed — skipping record.");
          continue;
        }
      }

      if (sdConnected) {
        xSemaphoreTake(logFileMutex, portMAX_DELAY);
        bool writeOk = false;
        if (logFile) {
          int written = logFile.printf("%s,%.6f,%.6f,%.2f,%.2f,%.2f,%d,%.2f\n",
                                       record.dateTime,
                                       record.lat, record.lon,
                                       record.alt, record.speed, record.course,
                                       record.sats, record.hdop);
          writeOk = (written > 0);
          if (writeSuccessCount % SD_FLUSH_INTERVAL == 0) {
            logFile.flush();
          }
        } else {
          DBG_F("[SD] ERROR: logFile handle is invalid.");
        }
        xSemaphoreGive(logFileMutex);

        if (!writeOk) {
          writeFailCount++;
          DBG_F("[SD] ERROR: Write failed (total fails: %lu) — triggering re-init.", (unsigned long)writeFailCount);
          sdConnected = false;
          currentError = SD_ERROR;
        } else {
          writeSuccessCount++;
          currentError = NO_ERROR;
          DBG_F("[SD] Write OK (record #%lu)", (unsigned long)writeSuccessCount);

          recordCount++;
          if (recordCount % SD_SPACE_CHECK_INTERVAL == 0) {
            DBG_F("[SD] Running periodic space check (every %d records)...", SD_SPACE_CHECK_INTERVAL);
            manageSDSpace();
          }
        }
      }
    }
  }
}

////////////////////////////////////////////////////////////////
// BT HELPER — LIST all files on SD card
////////////////////////////////////////////////////////////////
void btListFiles() {
  if (!sdConnected) {
    BT.println("ERROR: SD not available");
    DBG_F("[BT] LIST failed — SD not connected.");
    return;
  }

  FsFile root;
  root.open("/");

  FsFile entry;
  char entryName[32];
  uint8_t fileCount = 0;

  BT.println("BEGIN LIST");
  while (entry.openNext(&root, O_RDONLY)) {
    if (!entry.isDir()) {
      entry.getName(entryName, sizeof(entryName));
      uint32_t fileSize = entry.fileSize();
      BT.printf("%s %lu\n", entryName, (unsigned long)fileSize);
      DBG_F("[BT] LIST entry: %s (%lu bytes)", entryName, (unsigned long)fileSize);
      fileCount++;
    }
    entry.close();
  }
  root.close();

  BT.printf("END LIST (%u files)\n", fileCount);
  DBG_F("[BT] LIST complete — %u file(s) sent.", fileCount);
}

////////////////////////////////////////////////////////////////
// BT HELPER — UPLOAD a named file from SD over Bluetooth
// Protocol:
//   → client sends:  UPLOAD <filename>
//   ← device sends:  BEGIN FILE <filename> <size>\n
//                    <raw bytes in BT_UPLOAD_CHUNK_SIZE chunks>
//                    END FILE\n
//   or on error:     ERROR: <reason>\n
////////////////////////////////////////////////////////////////
void btUploadFile(const char *filename) {
  if (!sdConnected) {
    BT.println("ERROR: SD not available");
    DBG_F("[BT] UPLOAD failed — SD not connected.");
    return;
  }

  // Build full path (prefix '/' if not present)
  char fullPath[36];
  if (filename[0] == '/') {
    strncpy(fullPath, filename, sizeof(fullPath) - 1);
  } else {
    snprintf(fullPath, sizeof(fullPath), "/%s", filename);
  }

  // Check if trying to upload the currently open log file — flush first
  xSemaphoreTake(logFileMutex, portMAX_DELAY);
  bool isActiveLog = (strcmp(fullPath, activeLogFilename) == 0);
  if (isActiveLog && logFile) {
    logFile.flush();
    DBG_F("[BT] UPLOAD: flushed active log before reading.");
  }
  xSemaphoreGive(logFileMutex);

  FsFile uploadFile = SD.open(fullPath, O_RDONLY);
  if (!uploadFile) {
    BT.printf("ERROR: File not found: %s\n", fullPath);
    DBG_F("[BT] UPLOAD ERROR: cannot open %s", fullPath);
    return;
  }

  // Pause GPS task so it doesn't compete for SPI/SD bus during transfer
  if (gpsTaskHandle) {
    vTaskSuspend(gpsTaskHandle);
    gpsConnected = false;
    DBG_F("[BT] UPLOAD: GPS task suspended.");
  }

  uint32_t fileSize = uploadFile.fileSize();
  DBG_F("[BT] UPLOAD starting: %s (%lu bytes)", fullPath, (unsigned long)fileSize);

  BT.printf("BEGIN FILE %s %lu\n", fullPath, (unsigned long)fileSize);

  uint8_t chunkBuf[BT_UPLOAD_CHUNK_SIZE];
  uint32_t totalSent = 0;

  while (uploadFile.available()) {
    int bytesRead = uploadFile.read(chunkBuf, sizeof(chunkBuf));
    if (bytesRead <= 0) break;
    BT.write(chunkBuf, bytesRead);
    totalSent += bytesRead;
    btLastActivity = millis();  // Keep BT session alive during transfer
    DBG_F("[BT] UPLOAD progress: %lu / %lu bytes", (unsigned long)totalSent, (unsigned long)fileSize);
  }

  uploadFile.close();
  BT.println("\nEND FILE");
  DBG_F("[BT] UPLOAD complete: %lu bytes sent for %s", (unsigned long)totalSent, fullPath);

  // Resume GPS task
  if (gpsTaskHandle) {
    vTaskResume(gpsTaskHandle);
    DBG_F("[BT] UPLOAD: GPS task resumed.");
  }
}

////////////////////////////////////////////////////////////////
// BLUETOOTH TASK
////////////////////////////////////////////////////////////////
void bluetoothTask(void *parameter) {

  DBG_F("[BT] Task started. Starting Bluetooth as 'ESP32_GPS_Logger'...");
  BT.begin("ESP32_GPS_Logger");
  DBG_F("[BT] Bluetooth ready. Waiting for client...");

  bool wasConnected = false;

  while (true) {

    if (shutdownRequested) {
      DBG_F("[BT] Shutdown flag detected — stopping Bluetooth.");
      BT.end();
      vTaskSuspend(NULL);
    }

    bool isConnected = BT.hasClient();

    if (isConnected) {

      if (!wasConnected) {
        btLastActivity = millis();
        isBTActive = true;
        digitalWrite(LED_BT_PIN, HIGH);
        DBG_F("[BT] Client connected. Inactivity timeout: %lus", BT_INACTIVITY_TIMEOUT / 1000);
      }

      wasConnected = true;

      if (BT.available()) {
        String command = BT.readStringUntil('\n');
        command.trim();
        btLastActivity = millis();

        DBG_F("[BT] Command received: '%s'", command.c_str());

        if (command == "STATUS") {
          DBG_F("[BT] Sending status response.");
          BT.printf("GPS:%s SD:%s Error:%d Records:%lu\n",
                    gpsConnected ? "OK" : "NO",
                    sdConnected  ? "OK" : "NO",
                    (int)currentError,
                    (unsigned long)recordCount);
        }
        else if (command == "CLOSE") {
          DBG_F("[BT] CLOSE command — closing log file.");
          xSemaphoreTake(logFileMutex, portMAX_DELAY);
          if (logFile) {
            logFile.close();
            BT.println("File closed");
            DBG_F("[BT] Log file closed OK.");
          } else {
            BT.println("No open file");
            DBG_F("[BT] WARNING: No open file to close.");
          }
          xSemaphoreGive(logFileMutex);
        }
        else if (command == "LIST") {
          DBG_F("[BT] LIST command — enumerating SD files.");
          btListFiles();
        }
        else if (command.startsWith("UPLOAD ")) {
          String filename = command.substring(7);
          filename.trim();
          if (filename.length() == 0) {
            BT.println("ERROR: Usage: UPLOAD <filename>");
            DBG_F("[BT] UPLOAD command missing filename.");
          } else {
            DBG_F("[BT] UPLOAD command for file: '%s'", filename.c_str());
            btUploadFile(filename.c_str());
          }
        }
        else if (command == "SHUTDOWN") {
          // Also allow triggering shutdown via Bluetooth
          DBG_F("[BT] SHUTDOWN command received via Bluetooth.");
          BT.println("Shutting down...");
          shutdownRequested = true;
        }
        else {
          DBG_F("[BT] Unknown command: '%s'", command.c_str());
          BT.printf("Unknown command: %s\n", command.c_str());
          BT.println("Commands: STATUS | LIST | UPLOAD <filename> | CLOSE | SHUTDOWN");
        }
      }

      unsigned long inactiveMs = millis() - btLastActivity;
      if (inactiveMs > BT_INACTIVITY_TIMEOUT) {
        isBTActive = false;
        digitalWrite(LED_BT_PIN, LOW);
        DBG_F("[BT] Inactivity timeout reached (%lus idle) — going inactive.", inactiveMs / 1000);
      }

    } else {
      if (wasConnected) {
        DBG_F("[BT] Client disconnected.");
        isBTActive = false;
        digitalWrite(LED_BT_PIN, LOW);
      }
      wasConnected = false;
    }

    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

////////////////////////////////////////////////////////////////
// LED CONTROL TASK
////////////////////////////////////////////////////////////////
void ledControlTask(void *parameter) {

  DBG_F("[LED] Task started.");

  while (true) {

    if (shutdownRequested) {
      vTaskSuspend(NULL);
    }

    digitalWrite(LED_GPS_PIN, gpsConnected ? HIGH : LOW);

    if (currentError != NO_ERROR) {
      digitalWrite(LED_ERROR_PIN, !digitalRead(LED_ERROR_PIN));
      DBG_F("[LED] Error LED blinking — error code: %d", (int)currentError);
    } else {
      digitalWrite(LED_ERROR_PIN, LOW);
    }

    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

////////////////////////////////////////////////////////////////
// SETUP
////////////////////////////////////////////////////////////////
void setup() {

  Serial.begin(115200);
  while (!Serial) delay(10);

  // Check if we woke from deep sleep via button
  esp_sleep_wakeup_cause_t wakeReason = esp_sleep_get_wakeup_cause();
  if (wakeReason == ESP_SLEEP_WAKEUP_EXT0) {
    DBG_F("[INIT] Woke from deep sleep via button press.");
  } else {
    DBG_F("[INIT] Cold boot.");
  }

  DBG_F("[INIT] === ESP32 GPS Logger booting ===");
  DBG_F("[INIT] Compiled: %s %s", __DATE__, __TIME__);

  Serial2.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  DBG_F("[INIT] GPS UART2 started at %d baud (RX=%d TX=%d)", GPS_BAUD, GPS_RX_PIN, GPS_TX_PIN);

  pinMode(LED_GPS_PIN,   OUTPUT);
  pinMode(LED_BT_PIN,    OUTPUT);
  pinMode(LED_ERROR_PIN, OUTPUT);
  pinMode(BUTTON_PIN,    INPUT_PULLUP);

  // Attach shutdown button interrupt
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), onShutdownButton, FALLING);
  DBG_F("[INIT] GPIO pins configured. Shutdown button armed on pin %d.", BUTTON_PIN);

  logFileMutex = xSemaphoreCreateMutex();
  gpsMutex     = xSemaphoreCreateMutex();

  if (!logFileMutex || !gpsMutex) {
    Serial.println("[INIT] FATAL: Failed to create mutexes — halting.");
    while (true) vTaskDelay(portMAX_DELAY);
  }
  DBG_F("[INIT] Mutexes created OK.");

  gpsQueue = xQueueCreate(QUEUE_SIZE, sizeof(GpsRecord));
  if (!gpsQueue) {
    Serial.println("[INIT] FATAL: Failed to create GPS queue — halting.");
    while (true) vTaskDelay(portMAX_DELAY);
  }
  DBG_F("[INIT] GPS queue created (size: %d records of %d bytes each).",
        QUEUE_SIZE, sizeof(GpsRecord));

  
  xTaskCreate(ledControlTask,"LED Task", 2048, NULL, 1, NULL);
  xTaskCreate(bluetoothTask, "BT Task",  4096, NULL, 1, NULL);
  xTaskCreate(sdTask,        "SD Task",  4096, NULL, 2, NULL);
  xTaskCreate(gpsTask,       "GPS Task", 4096, NULL, 1, &gpsTaskHandle);
  
  DBG_F("[INIT] All tasks created. Handing over to FreeRTOS scheduler.");
}

////////////////////////////////////////////////////////////////
// LOOP (Unused — FreeRTOS handles execution)
////////////////////////////////////////////////////////////////
void loop() {
  vTaskDelay(portMAX_DELAY);
}
