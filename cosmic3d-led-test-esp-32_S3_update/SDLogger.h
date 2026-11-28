#ifndef SD_LOGGER_H
#define SD_LOGGER_H

#include <Arduino.h>
#include "FS.h"
#include "SD.h"
#include "SPI.h"

// Maximum length for state and G-code text in log records
#define LOGGER_STATE_STR_LEN 16
#define LOGGER_GCODE_STR_LEN 24

// Fixed-size circular buffer capacity in RAM (256 records ~28 KB)
#define LOGGER_BUFFER_CAPACITY 256

// Motion sample record structure (fixed size, zero dynamic memory allocation)
struct MotionLogRecord {
  uint32_t timestamp_ms;
  float r_target;
  float r_actual;
  float r_error;
  int32_t r_encoder;
  int16_t r_raw_encoder;
  int16_t r_pwm;
  int8_t r_dir;
  float theta_target;
  int16_t theta_steps; // Theta stepper position (steps)
  float z_target;
  float z_actual;
  float z_error;
  int32_t z_encoder;
  int16_t z_pwm;
  int8_t z_dir;
  char state[LOGGER_STATE_STR_LEN];
  float pid_r_p;
  float pid_r_i;
  float pid_r_d;
  float pid_r_out;
  float pid_z_p;
  float pid_z_i;
  float pid_z_d;
  float pid_z_out;
  int16_t gcode_id;
  char gcode_cmd[LOGGER_GCODE_STR_LEN];
};

// =============================================================================
// LOGGING ARCHITECTURE API (Section 5)
// =============================================================================

// Initialize SD logger subsystem, buffers, mutex, and background write task
void sdLoggerInit();

// Start a new logging session, creating a new timestamped CSV file
bool sdLoggerStartSession();

// High-speed non-blocking motion telemetry logger (called from PID/motion loop)
void sdLoggerLogMotion(float rTargetDeg, float rActualDeg, long rErrorCounts,
                       int rRawEncoder, long rEncoderCounts, int rPwm, int rDir,
                       float thetaTargetMm, int thetaSteps,
                       float zTargetMm, float zActualMm, float zErrorMm,
                       long zEncoderCounts, int zPwm, int zDir,
                       const char *stateStr);

// Log PID terms for active axis (P, I, D, setpoint, input, output)
void sdLoggerLogPID(int axis, float setpoint, float input, float output,
                    float p, float i, float d);

// Log G-code command metadata and polar targets
void sdLoggerLogGcode(int cmdId, const char *gcode, float x, float y, float z,
                      long targetR, int targetTheta, long targetZ);

// Log milestone machine events (e.g. HOMING, PAUSE, LIMIT_TRIP, COMPLETE)
void sdLoggerLogEvent(const char *eventName, const char *details = nullptr);

// Flush RAM buffer batches and synchronize FAT directory to SD card
void sdLoggerFlush();

// Flush remaining records and safely close active log file
void sdLoggerClose();

// =============================================================================
// DIAGNOSTIC & OPERATIONAL HELPERS
// =============================================================================

// Process queued records (called by background task or cooperatively in loop)
void sdLoggerProcess();

// Print status diagnostics to Serial (for 'LOG STATUS' command)
void sdLoggerPrintStatus();

// Query whether logging session is currently recording
bool sdLoggerIsActive();

// Query current log filename
const char* sdLoggerGetCurrentFilename();

// Query total records written in current session
uint32_t sdLoggerGetTotalRecords();

// Shared SPI/SD Card Mutex to prevent G-code reading and log writing bus collision
extern SemaphoreHandle_t sdCardMutex;

#endif // SD_LOGGER_H

