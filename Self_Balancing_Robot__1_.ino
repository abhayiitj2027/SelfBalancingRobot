//Self Balancing Robot - minimal fixes
#include <PID_v1.h>
#include <LMotorController.h>
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
 #include "Wire.h"
#endif

#define MIN_ABS_SPEED 30

MPU6050 mpu;
bool dmpReady = false;
uint8_t mpuIntStatus;
uint8_t devStatus;
uint16_t packetSize;
uint16_t fifoCount;
uint8_t fifoBuffer[64];

Quaternion q;
VectorFloat gravity;
float ypr[3];

double originalSetpoint = 180.0;
double setpoint = originalSetpoint;
double movingAngleOffset=0.1;
double input, output;

// Start with much smaller Ki for testing
// Start with much smaller Ki for testing
double Kp = 80.0;
double Ki = 9;   // reduced from 270
double Kd = 1;
PID pid(&input, &output, &setpoint, Kp, Ki, Kd, DIRECT);

double motorSpeedFactorLeft = 0.9;
double motorSpeedFactorRight = 0.9;

// L298N motor pins
int ENA = 11;  // Left motor PWM
int IN1 = 7;
int IN2 = 6;
int ENB = 9;   // Right motor PWM
int IN3 = 12;
int IN4 = 13;
LMotorController motorController(ENA, IN1, IN2, ENB, IN3, IN4, motorSpeedFactorLeft, motorSpeedFactorRight);

volatile bool mpuInterrupt = false;
void dmpDataReady() { mpuInterrupt = true; }

void setup() {
  Serial.begin(9600);
  delay(50);
  Serial.println("Starting...");

  #if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
  Wire.begin();
  TWBR = 24;
  #endif

  mpu.initialize();
  devStatus = mpu.dmpInitialize();
  mpu.setXGyroOffset(0);
  mpu.setYGyroOffset(0);
  mpu.setZGyroOffset(0);
  mpu.setZAccelOffset(0);

  if (devStatus == 0) {
    mpu.setDMPEnabled(true);
    attachInterrupt(digitalPinToInterrupt(2), dmpDataReady, RISING); // pin 2 = INT0 on UNO
    mpuIntStatus = mpu.getIntStatus();
    dmpReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();

    pid.SetMode(AUTOMATIC);
    pid.SetSampleTime(10);
    pid.SetOutputLimits(-255, 255);
  } else {
    Serial.print(F("DMP Initialization failed (code "));
    Serial.print(devStatus);
    Serial.println(F(")"));
  }
}

void loop() {
  if (!dmpReady) return;

  // If no interrupt yet, do small background PID compute to keep motors stable if needed
  while (!mpuInterrupt && fifoCount < packetSize) {
    // optional: could keep motors using last 'output'
    // but don't rely solely on this — real update should happen after reading new IMU data
    delay(1);
  }

  mpuInterrupt = false;
  mpuIntStatus = mpu.getIntStatus();
  fifoCount = mpu.getFIFOCount();

  if ((mpuIntStatus & 0x10) || fifoCount == 1024) {
    mpu.resetFIFO();
    Serial.println(F("FIFO overflow!"));
  } else if (mpuIntStatus & 0x02) {
    while (fifoCount < packetSize) fifoCount = mpu.getFIFOCount();
    mpu.getFIFOBytes(fifoBuffer, packetSize);
    fifoCount -= packetSize;

    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
    // compute input (consider mapping to -180..+180 later)
    input = ypr[1] * 180.0 / M_PI + 180.0;

    // Now compute PID for this new input and immediately drive motors
    if (pid.Compute()) {
      // safety clamp on output
      if (output > 255) output = 255;
      if (output < -255) output = -255;
      motorController.move(output, MIN_ABS_SPEED);
    }

    // debug prints
    Serial.print("I:");
    Serial.print(input);
    Serial.print("  O:");
    Serial.println(output);
  }
}