#include <Arduino.h>
#include <Wire.h>

const uint8_t MOTOR_COUNT = 4;

#define TCA9548A_ADDRESS 0x70
#define AS5600_ADDRESS 0x36   
#define AS5600_RAW_ANGLE_REGISTER 0x0C
#define I2C_SDA 8
#define I2C_SCL 9

const uint8_t encoderChannel[MOTOR_COUNT] = {0, 1, 2, 3};
const uint8_t motorPins[MOTOR_COUNT][2] = {
	// {6, 5}, {4, 3},{14, 7}, {15,16}, 
	{14,7}, {16,15}, {4, 3}, {5, 6}
};


// {6, 5}, {4, 3},{14, 7}, {16, 15}, 
// {14, 7}, {16, 15}, {6, 5}, {4, 3}
const int encoderDirection[MOTOR_COUNT] = {1, 1, 1, 1};

const float Kp[MOTOR_COUNT] = {2.0f, 4.5f, 2.0f, 0.25f};
const float Ki[MOTOR_COUNT] = {0.05f, 0.05f, 0.05f, 0.0f};
const float Kd[MOTOR_COUNT] = {0.5f, 0.35f, 0.5f, 0.05f};
const float INTEGRAL_LIMIT = 1500.0f;
const long INTEGRAL_ACTIVE_ZONE = 100; // Only accumulate integral within 100 counts to prevent windup

// Minimum PWM to overcome motor & gearbox static friction (stiction deadband)
const int MIN_PWM[MOTOR_COUNT] = {45, 45, 45, 45};
const int MAX_PWM = 160;

const long MOTION_TOLERANCE_COUNTS = 5;
const long MAX_SAFE_ENCODER_COUNT = 100000;
const long MAX_TARGET_COUNT = 100000;
const unsigned long MOTION_TIMEOUT_MS = 15000;
const unsigned long STATUS_INTERVAL_MS = 500;

long encoderCount[MOTOR_COUNT] = {0, 0, 0, 0};
long lastAngle[MOTOR_COUNT] = {0, 0, 0, 0};
long totalRotations[MOTOR_COUNT] = {0, 0, 0, 0};
long motionTarget[MOTOR_COUNT] = {0, 0, 0, 0};
float integral[MOTOR_COUNT] = {0, 0, 0, 0};
long prevError[MOTOR_COUNT] = {0, 0, 0, 0};
bool encoderAngleValid[MOTOR_COUNT] = {false, false, false, false};

unsigned long lastPIDTime = 0;
unsigned long lastStatusTime = 0;
unsigned long motionStartTime = 0;
bool motionActive = false;

bool selectI2CChannel(uint8_t channel) {
	if (channel > 7) return false;
	Wire.beginTransmission(TCA9548A_ADDRESS);
	Wire.write((uint8_t)(1 << channel));
	return Wire.endTransmission() == 0;
}

bool readAS5600RawAngle(uint16_t& angle) {
	Wire.beginTransmission(AS5600_ADDRESS);
	Wire.write(AS5600_RAW_ANGLE_REGISTER);
	if (Wire.endTransmission(false) != 0) return false;
	if (Wire.requestFrom((uint8_t)AS5600_ADDRESS, (uint8_t)2) != 2) return false;
	angle = (((uint16_t)Wire.read() << 8) | Wire.read()) & 0x0FFF;
	return true;
}

void initAS5600() {
	Wire.begin(I2C_SDA, I2C_SCL);
	Wire.setClock(400000);
	for (int i = 0; i < MOTOR_COUNT; i++) {
		if (!selectI2CChannel(encoderChannel[i])) {
			Serial.printf("[AS5600] Motor %c channel %d selection failed\n", 'A' + i, encoderChannel[i]);
			continue;
		}
		delay(5);
		uint16_t angle;
		if (readAS5600RawAngle(angle)) {
			lastAngle[i] = angle;
			encoderAngleValid[i] = true;
			Serial.printf("[AS5600] Motor %c channel %d angle=%u\n", 'A' + i, encoderChannel[i], angle);
		} else {
			Serial.printf("[AS5600] Motor %c read failed\n", 'A' + i);
		}
	}
}

void updateEncoderFromAS5600(int motorIndex) {
	if (motorIndex < 0 || motorIndex >= MOTOR_COUNT) return;
	if (!selectI2CChannel(encoderChannel[motorIndex])) return;

	uint16_t currentAngle;
	if (!readAS5600RawAngle(currentAngle)) return;
	if (!encoderAngleValid[motorIndex]) {
		lastAngle[motorIndex] = currentAngle;
		encoderAngleValid[motorIndex] = true;
		return;
	}

	long diff = (long)currentAngle - lastAngle[motorIndex];
	if (diff > 2048) {
		diff -= 4096;
		totalRotations[motorIndex]--;
	} else if (diff < -2048) {
		diff += 4096;
		totalRotations[motorIndex]++;
	}
	if (abs(diff) > 2048) return;

	if (motorIndex == 1) {
		diff = -diff;
	}

	encoderCount[motorIndex] += diff * encoderDirection[motorIndex];
	lastAngle[motorIndex] = currentAngle;
}

void stopAllMotors() {
	for (int i = 0; i < MOTOR_COUNT; i++) {
		analogWrite(motorPins[i][0], 0);
		analogWrite(motorPins[i][1], 0);
	}
}

void initializeEncoderPositionsToZero() {
	stopAllMotors();
	for (int i = 0; i < MOTOR_COUNT; i++) {
		uint16_t angle;
		encoderAngleValid[i] = false;
		if (selectI2CChannel(encoderChannel[i])) {
			delay(5);
			if (readAS5600RawAngle(angle)) {
				lastAngle[i] = angle;
				encoderAngleValid[i] = true;
			}
		}
		encoderCount[i] = 0;
		motionTarget[i] = 0;
		integral[i] = 0.0f;
		prevError[i] = 0;
		totalRotations[i] = 0;
	}
	motionActive = false;
	lastPIDTime = millis();
	Serial.println("[ZERO] Current encoder positions established as zero.");
}

float calculatePID(int motorIndex, long targetPosition, float dt) {
	long error = targetPosition - encoderCount[motorIndex];
	
	// Only integrate when within the active zone to eliminate steady-state error without windup
	if (abs(error) <= INTEGRAL_ACTIVE_ZONE) {
		integral[motorIndex] = constrain(integral[motorIndex] + (float)error * dt,
			-INTEGRAL_LIMIT, INTEGRAL_LIMIT);
	} else {
		integral[motorIndex] = 0.0f;
	}

	float derivative = dt > 0.0f ? ((float)(error - prevError[motorIndex])) / dt : 0.0f;
	prevError[motorIndex] = error;
	return Kp[motorIndex] * (float)error + Ki[motorIndex] * integral[motorIndex] + Kd[motorIndex] * derivative;
}

void driveMotor(int motorIndex, float output) {
	if (motorIndex < 0 || motorIndex >= MOTOR_COUNT) return;
	int pwm = constrain((int)fabsf(output), 0, MAX_PWM);

	// Deadband compensation: apply minimum PWM to overcome static friction when output is commanded
	if (pwm > 0 && pwm < MIN_PWM[motorIndex]) {
		pwm = MIN_PWM[motorIndex];
	}

	if (output > 0.0f) {
		analogWrite(motorPins[motorIndex][0], 0);
		analogWrite(motorPins[motorIndex][1], pwm);
	} else if (output < 0.0f) {
		analogWrite(motorPins[motorIndex][0], pwm);
		analogWrite(motorPins[motorIndex][1], 0);
	} else {
		analogWrite(motorPins[motorIndex][0], 0);
		analogWrite(motorPins[motorIndex][1], 0);
	}
}

bool encodersOutOfRange() {
	for (int i = 0; i < MOTOR_COUNT; i++) {
		if (abs(encoderCount[i]) > MAX_SAFE_ENCODER_COUNT) return true;
	}

	return false;
}

bool targetsOutOfRange() {
	for (int i = 0; i < MOTOR_COUNT; i++) {
		if (abs(motionTarget[i]) > MAX_TARGET_COUNT) return true;
	}
	return false;
}

void printStatus() {
	for (int i = 0; i < MOTOR_COUNT; i++) {
		if (i > 0) Serial.print(" | ");
		Serial.printf("%c T:%ld E:%ld Err:%ld", 'A' + i, motionTarget[i],
			encoderCount[i], motionTarget[i] - encoderCount[i]);
	}
	Serial.println();
}

bool parseDirectTargetCommand(const String& command, int& motorIndex, long& target) {
	if (command.length() < 2) return false;
	char motor = command.charAt(0);
	if (motor == 'Z') {
		motorIndex = 1; // Motor B is Z
	} else {
		motorIndex = motor - 'A';
	}
	if (motorIndex < 0 || motorIndex >= MOTOR_COUNT) return false;

	int valueStart = 1;
	while (valueStart < (int)command.length() && command.charAt(valueStart) == ' ') {
		valueStart++;
	}
	if (valueStart >= (int)command.length()) return false;

	bool negative = command.charAt(valueStart) == '-';
	if (negative || command.charAt(valueStart) == '+') valueStart++;
	if (valueStart >= (int)command.length()) return false;

	long magnitude = 0;
	for (int i = valueStart; i < (int)command.length(); i++) {
		char digit = command.charAt(i);
		if (digit < '0' || digit > '9') return false;
		if (magnitude > (MAX_TARGET_COUNT - (digit - '0')) / 10) return false;
		magnitude = magnitude * 10 + (digit - '0');
	}
	target = negative ? -magnitude : magnitude;
	return true;
}

void handleCommand(String command) {
	command.trim();
	if (command.length() == 0) return;

	if (command.equalsIgnoreCase("ZERO")) {
		initializeEncoderPositionsToZero();
		return;
	}
	if (command.equalsIgnoreCase("STOP")) {
		stopAllMotors();
		motionActive = false;
		Serial.println("[STOP] Motor outputs disabled; targets unchanged.");
		return;
	}
	if (command.equalsIgnoreCase("STATUS")) {
		printStatus();
		return;
	}

	command.toUpperCase();
	int motorIndex;
	long target;
	if (!parseDirectTargetCommand(command, motorIndex, target)) {
		Serial.println("[ERROR] Use A1000, B-500, C2000, D-1500, Z1000, ZERO, STOP, or STATUS.");
		return;
	}

	motionTarget[motorIndex] = target;
	motionActive = true;
	motionStartTime = millis();
	Serial.printf("[CMD] Motor %c target = %ld counts\n", 'A' + motorIndex, target);
}

void executeMotionControl() {
	for (int i = 0; i < MOTOR_COUNT; i++) updateEncoderFromAS5600(i);
	if (!motionActive) return;

	if (encodersOutOfRange()) {
		stopAllMotors();
		motionActive = false;
		Serial.println("[SAFETY] Motion stopped: encoder count exceeded safety limit.");
		return;
	}
	if (targetsOutOfRange()) {
		stopAllMotors();
		motionActive = false;
		Serial.println("[SAFETY] Motion stopped: target count exceeded safety limit.");
		return;
	}
	if (millis() - motionStartTime > MOTION_TIMEOUT_MS) {
		stopAllMotors();
		motionActive = false;
		printStatus();
		Serial.printf("[SAFETY] Motion stopped: timeout exceeded (%lu ms). Target not reached.\n", MOTION_TIMEOUT_MS);
		return;
	}

	unsigned long now = millis();
	float dt = (now - lastPIDTime) / 1000.0f;
	if (dt <= 0.0f) dt = 0.001f;
	lastPIDTime = now;
	bool allReached = true;
	for (int i = 0; i < MOTOR_COUNT; i++) {
		long error = motionTarget[i] - encoderCount[i];
		if (abs(error) <= MOTION_TOLERANCE_COUNTS) {
			driveMotor(i, 0.0f);
			integral[i] = 0.0f;
			prevError[i] = 0;
		} else {
			allReached = false;
			float output = constrain(calculatePID(i, motionTarget[i], dt), -255.0f, 255.0f);
			driveMotor(i, output);
		}
	}
	if (allReached) {
		stopAllMotors();
		motionActive = false;
		printStatus();
		Serial.println("[MOTION] ALL TARGETS REACHED");
	}
}

void setup() {
	Serial.begin(115200);
	for (int i = 0; i < MOTOR_COUNT; i++) {
		pinMode(motorPins[i][0], OUTPUT);
		pinMode(motorPins[i][1], OUTPUT);
	}
	stopAllMotors();
	initAS5600();
	initializeEncoderPositionsToZero();
	lastPIDTime = millis();
	lastStatusTime = millis();
	Serial.println("[READY] Direct encoder-count PID controller");
	Serial.println("[READY] Commands: A1000, B-500, C2000, D-1500, Z1000, ZERO, STOP, STATUS");
}

void loop() {
	if (Serial.available()) handleCommand(Serial.readStringUntil('\n'));
	executeMotionControl();
	if (millis() - lastStatusTime >= STATUS_INTERVAL_MS) {
		lastStatusTime = millis();
		if (motionActive) printStatus();
	}
}
