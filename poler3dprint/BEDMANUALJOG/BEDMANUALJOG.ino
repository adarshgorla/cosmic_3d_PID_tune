#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ============================================================
// HARDWARE
// ============================================================

const uint8_t MOTOR_COUNT = 4;

#define TCA9548A_ADDRESS        0x70
#define AS5600_ADDRESS          0x36
#define AS5600_RAW_ANGLE_REG    0x0C

#define I2C_SDA 8
#define I2C_SCL 9

// AS5600 channels on TCA9548A
const uint8_t encoderChannel[MOTOR_COUNT] = {
  0, 1, 2, 3
};

// Motor driver pins
const uint8_t motorPins[MOTOR_COUNT][2] = {
  {14, 7},   // Motor A
  {15, 16},  // Motor B
  {6, 5},    // Motor C
  {4, 3}     // Motor D
};

// ============================================================
// ENCODER
// ============================================================

// AS5600 = 12-bit absolute angle
const long AS5600_COUNTS_PER_REV = 4096;

// Change this if encoder direction is opposite to desired
const int encoderDirection[MOTOR_COUNT] = {
  1, 1, 1, 1
};

// ============================================================
// MOTOR CONTROL
// ============================================================

const int DEFAULT_PWM = 80;
const int MIN_PWM = 45;
const int MAX_PWM = 255;

int jogPWM = DEFAULT_PWM;

// ============================================================
// ENCODER VARIABLES
// ============================================================

// Continuous accumulated encoder count
long encoderCount[MOTOR_COUNT] = {
  0, 0, 0, 0
};

// Previous AS5600 angle
uint16_t lastAngle[MOTOR_COUNT] = {
  0, 0, 0, 0
};

bool encoderValid[MOTOR_COUNT] = {
  false, false, false, false
};

// ============================================================
// BED CALIBRATION
// ============================================================

// Select which motor is connected to the rotating bed
// A = 0
// B = 1
// C = 2
// D = 3

const int BED_MOTOR = 1;

// Motor pulley diameter supplied by you
const float MOTOR_PULLEY_DIAMETER_MM = 26.20f;

// Calibration reference count
long calibrationStartCount = 0;

// ============================================================
// MOTOR STATE
// ============================================================

enum MotorDirection {
  MOTOR_STOP = 0,
  MOTOR_CCW,
  MOTOR_CW
};

MotorDirection motorDirection[MOTOR_COUNT] = {
  MOTOR_STOP,
  MOTOR_STOP,
  MOTOR_STOP,
  MOTOR_STOP
};

// ============================================================
// I2C FUNCTIONS
// ============================================================

bool selectI2CChannel(uint8_t channel)
{
  if (channel > 7)
    return false;

  Wire.beginTransmission(TCA9548A_ADDRESS);
  Wire.write((uint8_t)(1 << channel));

  return Wire.endTransmission() == 0;
}


bool readAS5600RawAngle(uint16_t &angle)
{
  Wire.beginTransmission(AS5600_ADDRESS);
  Wire.write(AS5600_RAW_ANGLE_REG);

  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom((uint8_t)AS5600_ADDRESS, (uint8_t)2) != 2)
    return false;

  angle = (((uint16_t)Wire.read() << 8) |
           Wire.read()) & 0x0FFF;

  return true;
}


// ============================================================
// INITIALIZE ENCODERS
// ============================================================

void initializeEncoders()
{
  Serial.println();
  Serial.println("[ENCODER] Initializing AS5600 encoders...");

  for (int i = 0; i < MOTOR_COUNT; i++)
  {
    if (!selectI2CChannel(encoderChannel[i]))
    {
      Serial.printf(
        "[ERROR] Motor %c: TCA channel selection failed\n",
        'A' + i
      );
      continue;
    }

    delay(5);

    uint16_t angle;

    if (readAS5600RawAngle(angle))
    {
      lastAngle[i] = angle;
      encoderValid[i] = true;

      Serial.printf(
        "[ENCODER] Motor %c: angle = %u\n",
        'A' + i,
        angle
      );
    }
    else
    {
      Serial.printf(
        "[ERROR] Motor %c: AS5600 read failed\n",
        'A' + i
      );

      encoderValid[i] = false;
    }
  }
}


// ============================================================
// UPDATE ENCODER COUNTS
// ============================================================

void updateEncoder(int motorIndex)
{
  if (motorIndex < 0 || motorIndex >= MOTOR_COUNT)
    return;

  if (!selectI2CChannel(encoderChannel[motorIndex]))
    return;

  uint16_t currentAngle;

  if (!readAS5600RawAngle(currentAngle))
    return;

  // First valid reading
  if (!encoderValid[motorIndex])
  {
    lastAngle[motorIndex] = currentAngle;
    encoderValid[motorIndex] = true;
    return;
  }

  long diff =
    (long)currentAngle -
    (long)lastAngle[motorIndex];

  // Handle 4095 -> 0 wrap
  if (diff > 2048)
  {
    diff -= 4096;
  }
  else if (diff < -2048)
  {
    diff += 4096;
  }

  // Apply encoder direction
  diff *= encoderDirection[motorIndex];

  encoderCount[motorIndex] += diff;

  lastAngle[motorIndex] = currentAngle;
}


// ============================================================
// UPDATE ALL ENCODERS
// ============================================================

void updateAllEncoders()
{
  for (int i = 0; i < MOTOR_COUNT; i++)
  {
    updateEncoder(i);
  }
}


// ============================================================
// MOTOR CONTROL
// ============================================================

void stopMotor(int motorIndex)
{
  if (motorIndex < 0 || motorIndex >= MOTOR_COUNT)
    return;

  analogWrite(motorPins[motorIndex][0], 0);
  analogWrite(motorPins[motorIndex][1], 0);

  motorDirection[motorIndex] = MOTOR_STOP;
}


void stopAllMotors()
{
  for (int i = 0; i < MOTOR_COUNT; i++)
  {
    stopMotor(i);
  }
}


// ============================================================
// DRIVE MOTOR
// ============================================================

void driveMotor(
  int motorIndex,
  MotorDirection direction
)
{
  if (motorIndex < 0 || motorIndex >= MOTOR_COUNT)
    return;

  if (direction == MOTOR_STOP)
  {
    stopMotor(motorIndex);
    return;
  }

  int pwm = constrain(
    jogPWM,
    MIN_PWM,
    MAX_PWM
  );

  if (direction == MOTOR_CCW)
  {
    // Direction 1
    analogWrite(
      motorPins[motorIndex][0],
      0
    );

    analogWrite(
      motorPins[motorIndex][1],
      pwm
    );
  }
  else if (direction == MOTOR_CW)
  {
    // Direction 2
    analogWrite(
      motorPins[motorIndex][0],
      pwm
    );

    analogWrite(
      motorPins[motorIndex][1],
      0
    );
  }

  motorDirection[motorIndex] = direction;
}


// ============================================================
// PRINT ENCODER STATUS
// ============================================================

void printEncoderStatus()
{
  updateAllEncoders();

  Serial.println();
  Serial.println("========== ENCODER STATUS ==========");

  for (int i = 0; i < MOTOR_COUNT; i++)
  {
    Serial.printf(
      "Motor %c : %ld counts | Angle: %u\n",
      'A' + i,
      encoderCount[i],
      lastAngle[i]
    );
  }

  Serial.println("====================================");
}


// ============================================================
// CALIBRATION ZERO
// ============================================================

void setCalibrationZero()
{
  updateAllEncoders();

  calibrationStartCount =
    encoderCount[BED_MOTOR];

  Serial.println();
  Serial.println("====================================");
  Serial.println("[CALIBRATION] ZERO SET");
  Serial.printf(
    "Bed motor: %c\n",
    'A' + BED_MOTOR
  );
  Serial.printf(
    "Starting encoder count: %ld\n",
    calibrationStartCount
  );
  Serial.println(
    "Now rotate the bed EXACTLY one full revolution."
  );
  Serial.println(
    "Return the physical reference mark to its starting position."
  );
  Serial.println("Then press P.");
  Serial.println("====================================");
}


// ============================================================
// CALCULATE BED PULLEY
// ============================================================

void printCalibrationResult()
{
  updateAllEncoders();

  long currentCount =
    encoderCount[BED_MOTOR];

  long countsPerBedRotation =
    currentCount - calibrationStartCount;

  long absoluteCounts =
    labs(countsPerBedRotation);

  if (absoluteCounts == 0)
  {
    Serial.println();
    Serial.println("[ERROR] No encoder movement detected.");
    return;
  }

  // Motor revolutions represented by encoder counts
  float motorRevolutions =
    (float)absoluteCounts /
    (float)AS5600_COUNTS_PER_REV;

  // If the belt drive is ideal:
  //
  // Motor pulley circumference × motor revolutions
  // =
  // bed pulley circumference
  //
  // Therefore:
  //
  // bed pulley diameter =
  // motor pulley diameter × motor revolutions

  float effectiveBedPulleyDiameter =
    MOTOR_PULLEY_DIAMETER_MM *
    motorRevolutions;

  float effectiveBedPulleyCircumference =
    effectiveBedPulleyDiameter *
    PI;

  // Motor rotations per bed rotation
  float motorRotationsPerBedRotation =
    motorRevolutions;

  Serial.println();
  Serial.println();
  Serial.println("============================================");
  Serial.println("          BED ROTATION CALIBRATION");
  Serial.println("============================================");

  Serial.printf(
    "Bed motor                 : %c\n",
    'A' + BED_MOTOR
  );

  Serial.printf(
    "Start encoder count       : %ld\n",
    calibrationStartCount
  );

  Serial.printf(
    "End encoder count         : %ld\n",
    currentCount
  );

  Serial.printf(
    "Encoder count difference  : %ld\n",
    countsPerBedRotation
  );

  Serial.printf(
    "Absolute counts           : %ld\n",
    absoluteCounts
  );

  Serial.printf(
    "AS5600 counts/revolution  : %ld\n",
    AS5600_COUNTS_PER_REV
  );

  Serial.printf(
    "Motor revolutions         : %.6f\n",
    motorRevolutions
  );

  Serial.printf(
    "Motor pulley diameter     : %.3f mm\n",
    MOTOR_PULLEY_DIAMETER_MM
  );

  Serial.printf(
    "Effective bed pulley dia. : %.3f mm\n",
    effectiveBedPulleyDiameter
  );

  Serial.printf(
    "Effective bed pulley circ.: %.3f mm\n",
    effectiveBedPulleyCircumference
  );

  Serial.printf(
    "Motor rev / bed rev       : %.6f\n",
    motorRotationsPerBedRotation
  );

  Serial.println("--------------------------------------------");

  Serial.printf(
    "COUNTS_PER_BED_ROTATION = %ld\n",
    absoluteCounts
  );

  Serial.println("============================================");
  Serial.println();
}


// ============================================================
// PRINT HELP
// ============================================================

void printHelp()
{
  Serial.println();
  Serial.println("============== BED JOG CALIBRATION ==============");

  Serial.println();
  Serial.println("BED MOTOR:");
  Serial.println("  L = Rotate anticlockwise");
  Serial.println("  R = Rotate clockwise");
  Serial.println("  S = Stop");

  Serial.println();
  Serial.println("CALIBRATION:");
  Serial.println("  Z = Set current position as calibration zero");
  Serial.println("  P = Print one-rotation calibration result");

  Serial.println();
  Serial.println("SPEED:");
  Serial.println("  + = Increase PWM");
  Serial.println("  - = Decrease PWM");

  Serial.println();
  Serial.println("OTHER:");
  Serial.println("  E = Print encoder status");
  Serial.println("  H = Print this help");

  Serial.println();
  Serial.printf(
    "Current PWM = %d\n",
    jogPWM
  );

  Serial.println("=================================================");
  Serial.println();
}


// ============================================================
// SERIAL COMMAND HANDLER
// ============================================================

void handleCommand(String command)
{
  command.trim();

  if (command.length() == 0)
    return;

  command.toUpperCase();

  char cmd = command.charAt(0);

  // ----------------------------------------------------------
  // LEFT = ANTICLOCKWISE
  // ----------------------------------------------------------

  if (cmd == 'L')
  {
    driveMotor(
      BED_MOTOR,
      MOTOR_CCW
    );

    Serial.printf(
      "[JOG] Bed motor %c = ANTICLOCKWISE | PWM=%d\n",
      'A' + BED_MOTOR,
      jogPWM
    );

    return;
  }

  // ----------------------------------------------------------
  // RIGHT = CLOCKWISE
  // ----------------------------------------------------------

  if (cmd == 'R')
  {
    driveMotor(
      BED_MOTOR,
      MOTOR_CW
    );

    Serial.printf(
      "[JOG] Bed motor %c = CLOCKWISE | PWM=%d\n",
      'A' + BED_MOTOR,
      jogPWM
    );

    return;
  }

  // ----------------------------------------------------------
  // STOP
  // ----------------------------------------------------------

  if (cmd == 'S')
  {
    stopAllMotors();

    Serial.println(
      "[STOP] Bed motor stopped."
    );

    return;
  }

  // ----------------------------------------------------------
  // CALIBRATION ZERO
  // ----------------------------------------------------------

  if (cmd == 'Z')
  {
    setCalibrationZero();
    return;
  }

  // ----------------------------------------------------------
  // CALIBRATION RESULT
  // ----------------------------------------------------------

  if (cmd == 'P')
  {
    printCalibrationResult();
    return;
  }

  // ----------------------------------------------------------
  // ENCODER STATUS
  // ----------------------------------------------------------

  if (cmd == 'E')
  {
    printEncoderStatus();
    return;
  }

  // ----------------------------------------------------------
  // INCREASE PWM
  // ----------------------------------------------------------

  if (cmd == '+')
  {
    jogPWM += 5;

    if (jogPWM > MAX_PWM)
      jogPWM = MAX_PWM;

    Serial.printf(
      "[SPEED] PWM = %d\n",
      jogPWM
    );

    // Re-apply current direction immediately
    if (motorDirection[BED_MOTOR] != MOTOR_STOP)
    {
      driveMotor(
        BED_MOTOR,
        motorDirection[BED_MOTOR]
      );
    }

    return;
  }

  // ----------------------------------------------------------
  // DECREASE PWM
  // ----------------------------------------------------------

  if (cmd == '-')
  {
    jogPWM -= 5;

    if (jogPWM < MIN_PWM)
      jogPWM = MIN_PWM;

    Serial.printf(
      "[SPEED] PWM = %d\n",
      jogPWM
    );

    // Re-apply current direction immediately
    if (motorDirection[BED_MOTOR] != MOTOR_STOP)
    {
      driveMotor(
        BED_MOTOR,
        motorDirection[BED_MOTOR]
      );
    }

    return;
  }

  // ----------------------------------------------------------
  // HELP
  // ----------------------------------------------------------

  if (cmd == 'H')
  {
    printHelp();
    return;
  }

  Serial.println(
    "[ERROR] Unknown command. Press H for help."
  );
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
  Serial.begin(115200);

  delay(1000);

  Serial.println();
  Serial.println("============================================");
  Serial.println("     BED MANUAL JOG + CALIBRATION");
  Serial.println("============================================");

  // Motor outputs
  for (int i = 0; i < MOTOR_COUNT; i++)
  {
    pinMode(
      motorPins[i][0],
      OUTPUT
    );

    pinMode(
      motorPins[i][1],
      OUTPUT
    );
  }

  stopAllMotors();

  // I2C
  Wire.begin(
    I2C_SDA,
    I2C_SCL
  );

  Wire.setClock(400000);

  // Encoder initialization
  initializeEncoders();

  Serial.println();

  Serial.printf(
    "[CONFIG] Bed motor = %c\n",
    'A' + BED_MOTOR
  );

  Serial.printf(
    "[CONFIG] Motor pulley diameter = %.2f mm\n",
    MOTOR_PULLEY_DIAMETER_MM
  );

  Serial.printf(
    "[CONFIG] AS5600 = %ld counts/revolution\n",
    AS5600_COUNTS_PER_REV
  );

  printHelp();
}


// ============================================================
// LOOP
// ============================================================

void loop()
{
  // Continuously update encoders
  updateAllEncoders();

  // Serial commands
  if (Serial.available())
  {
    String command =
      Serial.readStringUntil('\n');

    handleCommand(command);
  }

  // Small delay to avoid excessive I2C traffic
  delay(2);
}