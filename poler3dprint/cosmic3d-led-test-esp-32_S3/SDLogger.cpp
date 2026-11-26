#include "SDLogger.h"
#include <time.h>
#include <sys/time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

// Circular buffer state in RAM
static MotionLogRecord logRingBuffer[LOGGER_BUFFER_CAPACITY];
static size_t ringHead = 0;
static size_t ringTail = 0;
static size_t ringCount = 0;
static uint32_t overflowCount = 0;
static uint32_t totalRecordsWritten = 0;
static uint32_t writeErrors = 0;
static bool isLoggingActive = false;

static char currentFilename[64] = "";
static File logFile;
static unsigned long lastAutoFlushMs = 0;
static unsigned long sessionStartTimeMs = 0;

SemaphoreHandle_t sdCardMutex = NULL;
static portMUX_TYPE ringBufferMux = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t sdLoggerTaskHandle = NULL;

// Cached PID terms for axis 0 (R) and 1 (Z)
static float currentPID_P[4] = {0.0f, 0.0f, 0.0f, 0.0f};
static float currentPID_I[4] = {0.0f, 0.0f, 0.0f, 0.0f};
static float currentPID_D[4] = {0.0f, 0.0f, 0.0f, 0.0f};
static float currentPID_Out[4] = {0.0f, 0.0f, 0.0f, 0.0f};
static float currentPID_Setpoint[4] = {0.0f, 0.0f, 0.0f, 0.0f};
static float currentPID_Input[4] = {0.0f, 0.0f, 0.0f, 0.0f};

// Cached G-code context
static int currentGcodeId = -1;
static char currentGcodeCmd[LOGGER_GCODE_STR_LEN] = "NONE";

// CSV Header matching specification (first 14 columns match example format,
// followed by full diagnostics requested in Section 2)
static const char CSV_HEADER[] =
    "timestamp_ms,R_target,R_actual,R_error,R_encoder,R_pwm,Theta_target,Theta_servo,"
    "Z_target,Z_actual,Z_error,Z_encoder,Z_pwm,state,R_raw_encoder,R_dir,Theta_actual,"
    "Z_dir,PID_R_P,PID_R_I,PID_R_D,PID_R_out,PID_Z_P,PID_Z_I,PID_Z_D,PID_Z_out,gcode_id,gcode_cmd\n";

// =============================================================================
// INTERNAL HELPERS
// =============================================================================

static void generateSessionFilename(char *dest, size_t maxLen) {
  time_t now = time(nullptr);
  struct tm timeinfo;
  bool hasValidTime = (now > 1700000000 && gmtime_r(&now, &timeinfo));

  char baseName[40];
  if (hasValidTime) {
    strftime(baseName, sizeof(baseName), "POLAR400_%Y%m%d_%H%M%S", &timeinfo);
  } else {
    // Fallback if NTP/RTC not yet synced: use fixed date with system uptime HHMMSS
    unsigned long ms = millis();
    unsigned int h = (ms / 3600000UL) % 24;
    unsigned int m = (ms / 60000UL) % 60;
    unsigned int s = (ms / 1000UL) % 60;
    snprintf(baseName, sizeof(baseName), "POLAR400_20261113_%02u%02u%02u", h, m, s);
  }

  snprintf(dest, maxLen, "/%s.csv", baseName);

  // Guarantee unique filename if file already exists on SD card
  if (sdCardMutex && xSemaphoreTake(sdCardMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    int collisionIndex = 1;
    while (SD.exists(dest) && collisionIndex < 1000) {
      snprintf(dest, maxLen, "/%s_%d.csv", baseName, collisionIndex++);
    }
    xSemaphoreGive(sdCardMutex);
  }
}

// Background worker task pinned to Core 0 (runs asynchronously from Core 1 motor loop)
static void sdLoggerWorkerTask(void *pvParameters) {
  while (true) {
    if (isLoggingActive && ringCount > 0) {
      sdLoggerProcess();
    }
    vTaskDelay(pdMS_TO_TICKS(20)); // Service queue every 20ms
  }
}

// =============================================================================
// API IMPLEMENTATION
// =============================================================================

void sdLoggerInit() {
  if (sdCardMutex == NULL) {
    sdCardMutex = xSemaphoreCreateMutex();
  }

  // Reset circular buffer counters
  portENTER_CRITICAL(&ringBufferMux);
  ringHead = 0;
  ringTail = 0;
  ringCount = 0;
  overflowCount = 0;
  totalRecordsWritten = 0;
  writeErrors = 0;
  portEXIT_CRITICAL(&ringBufferMux);

  // Launch background worker task on Core 0
  if (sdLoggerTaskHandle == NULL) {
    xTaskCreatePinnedToCore(
        sdLoggerWorkerTask,
        "sdLoggerTask",
        4096,
        NULL,
        1,                     // Low priority to never starve critical tasks
        &sdLoggerTaskHandle,
        0                      // Core 0 (main Arduino loop is Core 1)
    );
  }

  Serial.println("[SD_LOGGER] Initialized. Background task active on Core 0.");
}

bool sdLoggerStartSession() {
  if (isLoggingActive) {
    Serial.printf("[SD_LOGGER] Session already running on file: %s\n", currentFilename);
    return true;
  }

  if (sdCardMutex == NULL) {
    sdLoggerInit();
  }

  if (xSemaphoreTake(sdCardMutex, pdMS_TO_TICKS(200)) != pdTRUE) {
    Serial.println("[SD_LOGGER] Failed to acquire SD bus mutex.");
    return false;
  }

  generateSessionFilename(currentFilename, sizeof(currentFilename));

  logFile = SD.open(currentFilename, FILE_WRITE);
  if (!logFile) {
    Serial.printf("[SD_LOGGER] Error: Failed to open %s for writing!\n", currentFilename);
    xSemaphoreGive(sdCardMutex);
    return false;
  }

  // Write CSV headers
  size_t headerLen = strlen(CSV_HEADER);
  size_t bytesWritten = logFile.write((const uint8_t *)CSV_HEADER, headerLen);
  logFile.flush();
  xSemaphoreGive(sdCardMutex);

  if (bytesWritten != headerLen) {
    Serial.println("[SD_LOGGER] Error writing CSV header.");
    logFile.close();
    return false;
  }

  portENTER_CRITICAL(&ringBufferMux);
  ringHead = 0;
  ringTail = 0;
  ringCount = 0;
  overflowCount = 0;
  totalRecordsWritten = 0;
  writeErrors = 0;
  isLoggingActive = true;
  sessionStartTimeMs = millis();
  lastAutoFlushMs = millis();
  portEXIT_CRITICAL(&ringBufferMux);

  Serial.printf("[SD_LOGGER] Recording started -> %s\n", currentFilename);
  sdLoggerLogEvent("SESSION_START", "Recording enabled");
  return true;
}

void sdLoggerLogMotion(float rTargetDeg, float rActualDeg, long rErrorCounts,
                       int rRawEncoder, long rEncoderCounts, int rPwm, int rDir,
                       float thetaTargetMm, int thetaServoDeg,
                       float zTargetMm, float zActualMm, float zErrorMm,
                       long zEncoderCounts, int zPwm, int zDir,
                       const char *stateStr) {
  if (!isLoggingActive) return;

  MotionLogRecord rec;
  rec.timestamp_ms = millis();
  rec.r_target = rTargetDeg;
  rec.r_actual = rActualDeg;
  rec.r_error = (float)rErrorCounts;
  rec.r_encoder = (int32_t)rEncoderCounts;
  rec.r_raw_encoder = (int16_t)rRawEncoder;
  rec.r_pwm = (int16_t)rPwm;
  rec.r_dir = (int8_t)rDir;

  rec.theta_target = thetaTargetMm;
  rec.theta_servo = (int16_t)thetaServoDeg;

  rec.z_target = zTargetMm;
  rec.z_actual = zActualMm;
  rec.z_error = zErrorMm;
  rec.z_encoder = (int32_t)zEncoderCounts;
  rec.z_pwm = (int16_t)zPwm;
  rec.z_dir = (int8_t)zDir;

  if (stateStr) {
    strncpy(rec.state, stateStr, sizeof(rec.state) - 1);
    rec.state[sizeof(rec.state) - 1] = '\0';
  } else {
    strcpy(rec.state, "UNKNOWN");
  }

  // Copy cached PID terms
  rec.pid_r_p = currentPID_P[0];
  rec.pid_r_i = currentPID_I[0];
  rec.pid_r_d = currentPID_D[0];
  rec.pid_r_out = currentPID_Out[0];

  rec.pid_z_p = currentPID_P[1];
  rec.pid_z_i = currentPID_I[1];
  rec.pid_z_d = currentPID_D[1];
  rec.pid_z_out = currentPID_Out[1];

  rec.gcode_id = (int16_t)currentGcodeId;
  strncpy(rec.gcode_cmd, currentGcodeCmd, sizeof(rec.gcode_cmd) - 1);
  rec.gcode_cmd[sizeof(rec.gcode_cmd) - 1] = '\0';

  // Push into bounded ring buffer in RAM with spinlock protection
  portENTER_CRITICAL(&ringBufferMux);
  if (ringCount >= LOGGER_BUFFER_CAPACITY) {
    // Buffer full: drop oldest record to avoid blocking the high-frequency control loop
    ringTail = (ringTail + 1) % LOGGER_BUFFER_CAPACITY;
    ringCount--;
    overflowCount++;
  }
  logRingBuffer[ringHead] = rec;
  ringHead = (ringHead + 1) % LOGGER_BUFFER_CAPACITY;
  ringCount++;
  portEXIT_CRITICAL(&ringBufferMux);
}

void sdLoggerLogPID(int axis, float setpoint, float input, float output,
                    float p, float i, float d) {
  if (axis >= 0 && axis < 4) {
    currentPID_Setpoint[axis] = setpoint;
    currentPID_Input[axis] = input;
    currentPID_Out[axis] = output;
    currentPID_P[axis] = p;
    currentPID_I[axis] = i;
    currentPID_D[axis] = d;
  }
}

void sdLoggerLogGcode(int cmdId, const char *gcode, float x, float y, float z,
                      long targetR, int targetTheta, long targetZ) {
  currentGcodeId = cmdId;
  if (gcode) {
    // Sanitize string to remove any commas or newlines that could distort CSV
    size_t i = 0, j = 0;
    while (gcode[i] != '\0' && j < sizeof(currentGcodeCmd) - 1) {
      if (gcode[i] != ',' && gcode[i] != '\r' && gcode[i] != '\n') {
        currentGcodeCmd[j++] = gcode[i];
      } else {
        currentGcodeCmd[j++] = ' ';
      }
      i++;
    }
    currentGcodeCmd[j] = '\0';
  } else {
    strcpy(currentGcodeCmd, "NONE");
  }

  // Record an event row noting the start of this G-code command
  sdLoggerLogEvent("GCODE_START", currentGcodeCmd);
}

void sdLoggerLogEvent(const char *eventName, const char *details) {
  if (!isLoggingActive) return;

  MotionLogRecord rec;
  memset(&rec, 0, sizeof(rec));
  rec.timestamp_ms = millis();
  if (eventName) {
    strncpy(rec.state, eventName, sizeof(rec.state) - 1);
    rec.state[sizeof(rec.state) - 1] = '\0';
  } else {
    strcpy(rec.state, "EVENT");
  }

  rec.gcode_id = (int16_t)currentGcodeId;
  if (details) {
    strncpy(rec.gcode_cmd, details, sizeof(rec.gcode_cmd) - 1);
    rec.gcode_cmd[sizeof(rec.gcode_cmd) - 1] = '\0';
  } else {
    strncpy(rec.gcode_cmd, currentGcodeCmd, sizeof(rec.gcode_cmd) - 1);
    rec.gcode_cmd[sizeof(rec.gcode_cmd) - 1] = '\0';
  }

  portENTER_CRITICAL(&ringBufferMux);
  if (ringCount >= LOGGER_BUFFER_CAPACITY) {
    ringTail = (ringTail + 1) % LOGGER_BUFFER_CAPACITY;
    ringCount--;
    overflowCount++;
  }
  logRingBuffer[ringHead] = rec;
  ringHead = (ringHead + 1) % LOGGER_BUFFER_CAPACITY;
  ringCount++;
  portEXIT_CRITICAL(&ringBufferMux);
}

void sdLoggerProcess() {
  if (!isLoggingActive || !logFile) return;

  // Batch buffer (1024 bytes holds ~8-12 formatted CSV lines)
  static char batchBuffer[1024];
  size_t batchLen = 0;
  size_t recordsToProcess = 0;

  portENTER_CRITICAL(&ringBufferMux);
  recordsToProcess = ringCount;
  if (recordsToProcess > 16) recordsToProcess = 16; // Process in chunks of 16 max
  portEXIT_CRITICAL(&ringBufferMux);

  if (recordsToProcess == 0) {
    // Periodically flush physical sectors even if idle
    if (millis() - lastAutoFlushMs >= 1000) {
      if (sdCardMutex && xSemaphoreTake(sdCardMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        logFile.flush();
        lastAutoFlushMs = millis();
        xSemaphoreGive(sdCardMutex);
      }
    }
    return;
  }

  // Dequeue and format records into batchBuffer
  size_t processedCount = 0;
  for (size_t i = 0; i < recordsToProcess; i++) {
    MotionLogRecord rec;
    portENTER_CRITICAL(&ringBufferMux);
    if (ringCount == 0) {
      portEXIT_CRITICAL(&ringBufferMux);
      break;
    }
    rec = logRingBuffer[ringTail];
    ringTail = (ringTail + 1) % LOGGER_BUFFER_CAPACITY;
    ringCount--;
    portEXIT_CRITICAL(&ringBufferMux);

    // Format single line into batch buffer
    // Note: Theta_actual is left empty (,,) per specification
    char line[160];
    int lineLen = snprintf(
        line, sizeof(line),
        "%lu,%.2f,%.2f,%.2f,%ld,%d,%.2f,%d,%.2f,%.2f,%.2f,%ld,%d,%s,%d,%d,,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%s\n",
        (unsigned long)rec.timestamp_ms,
        rec.r_target, rec.r_actual, rec.r_error, (long)rec.r_encoder, (int)rec.r_pwm,
        rec.theta_target, (int)rec.theta_servo,
        rec.z_target, rec.z_actual, rec.z_error, (long)rec.z_encoder, (int)rec.z_pwm,
        rec.state,
        (int)rec.r_raw_encoder, (int)rec.r_dir, (int)rec.z_dir,
        rec.pid_r_p, rec.pid_r_i, rec.pid_r_d, rec.pid_r_out,
        rec.pid_z_p, rec.pid_z_i, rec.pid_z_d, rec.pid_z_out,
        (int)rec.gcode_id, rec.gcode_cmd);

    if (lineLen > 0) {
      if (batchLen + (size_t)lineLen < sizeof(batchBuffer)) {
        memcpy(batchBuffer + batchLen, line, lineLen);
        batchLen += lineLen;
        processedCount++;
      } else {
        // Line doesn't fit in current batch; push record back and break
        portENTER_CRITICAL(&ringBufferMux);
        ringTail = (ringTail + LOGGER_BUFFER_CAPACITY - 1) % LOGGER_BUFFER_CAPACITY;
        ringCount++;
        portEXIT_CRITICAL(&ringBufferMux);
        break;
      }
    }
  }

  if (batchLen > 0) {
    if (sdCardMutex && xSemaphoreTake(sdCardMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      size_t written = logFile.write((const uint8_t *)batchBuffer, batchLen);
      if (written == batchLen) {
        totalRecordsWritten += processedCount;
        writeErrors = 0;
      } else {
        writeErrors++;
        Serial.printf("[SD_LOGGER] Partial write error (%u / %u bytes)\n", (unsigned int)written, (unsigned int)batchLen);
      }

      if (millis() - lastAutoFlushMs >= 1000) {
        logFile.flush();
        lastAutoFlushMs = millis();
      }
      xSemaphoreGive(sdCardMutex);

      // Handle card removal or persistent write failures safely
      if (writeErrors >= 5) {
        Serial.println("[SD_LOGGER] Repeated write failure; stopping recording safely.");
        sdLoggerClose();
      }
    } else {
      // Could not acquire mutex within 50ms; records were already dequeued so we drop or accept next cycle
    }
  }
}

void sdLoggerFlush() {
  if (!isLoggingActive || !logFile) return;

  // Drain any remaining records in ring buffer
  while (ringCount > 0 && writeErrors < 5) {
    sdLoggerProcess();
    vTaskDelay(pdMS_TO_TICKS(5));
  }

  if (sdCardMutex && xSemaphoreTake(sdCardMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    logFile.flush();
    lastAutoFlushMs = millis();
    xSemaphoreGive(sdCardMutex);
    Serial.println("[SD_LOGGER] Buffered records flushed to SD card.");
  }
}

void sdLoggerClose() {
  if (!isLoggingActive) {
    Serial.println("[SD_LOGGER] No active session to stop.");
    return;
  }

  sdLoggerLogEvent("SESSION_END", "Recording stopped");
  sdLoggerFlush();

  if (sdCardMutex && xSemaphoreTake(sdCardMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    logFile.flush();
    logFile.close();
    xSemaphoreGive(sdCardMutex);
  }

  isLoggingActive = false;
  unsigned long durationSec = (millis() - sessionStartTimeMs) / 1000;
  Serial.println("=================================================");
  Serial.printf("[SD_LOGGER] Session closed: %s\n", currentFilename);
  Serial.printf("[SD_LOGGER] Total Records: %u | Overflows: %u | Duration: %lu s\n",
                (unsigned int)totalRecordsWritten, (unsigned int)overflowCount, durationSec);
  Serial.println("=================================================");
}

void sdLoggerPrintStatus() {
  Serial.println("\n===== Cosmic Polar 400 SD Logger Status =====");
  Serial.printf("Session Active : %s\n", isLoggingActive ? "YES" : "NO");
  if (isLoggingActive) {
    Serial.printf("File Name      : %s\n", currentFilename);
    Serial.printf("Session Uptime : %lu s\n", (millis() - sessionStartTimeMs) / 1000);
    Serial.printf("Records Written: %u\n", (unsigned int)totalRecordsWritten);
  }
  Serial.printf("Buffer Capacity: %d records (~%d KB)\n", LOGGER_BUFFER_CAPACITY,
                (LOGGER_BUFFER_CAPACITY * sizeof(MotionLogRecord)) / 1024);
  Serial.printf("Buffer Queued  : %u records\n", (unsigned int)ringCount);
  Serial.printf("Buffer Overflow: %u records\n", (unsigned int)overflowCount);
  Serial.printf("Write Errors   : %u\n", (unsigned int)writeErrors);
  Serial.printf("Free Internal  : %u bytes\n", (unsigned int)ESP.getFreeHeap());
  Serial.println("=============================================\n");
}

bool sdLoggerIsActive() {
  return isLoggingActive;
}

const char* sdLoggerGetCurrentFilename() {
  return currentFilename;
}

uint32_t sdLoggerGetTotalRecords() {
  return totalRecordsWritten;
}

