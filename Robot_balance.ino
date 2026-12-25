
#include <Wire.h>

#define MPU_ADDR 0x68

#define ENA 25
#define IN1 26
#define IN2 27

#define ENB 33
#define IN3 16
#define IN4 17

float Kp = 20.0;
float Ki = 0.0;
float Kd = 0.8;

float setpoint = 0.0;

float error, previousError = 0;
float integral = 0;
float derivative;
float output;

float accAngle;
float gyroRate;
float angle = 0;

float gyroOffset = 0;

unsigned long previousTime;
float dt;

int maxSpeed = 255;
int minSpeed = 0;

int motorLeftDirection = 1;
int motorRightDirection = 1;

void readMPU() {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);

  Wire.requestFrom(MPU_ADDR, 14, true);

  int16_t ax = Wire.read() << 8 | Wire.read();
  int16_t ay = Wire.read() << 8 | Wire.read();
  int16_t az = Wire.read() << 8 | Wire.read();

  Wire.read();
  Wire.read();

  int16_t gx = Wire.read() << 8 | Wire.read();
  int16_t gy = Wire.read() << 8 | Wire.read();
  int16_t gz = Wire.read() << 8 | Wire.read();

  accAngle = atan2((float)ay, (float)az) * 180.0 / PI;

  gyroRate = (float)gx / 131.0;
}

void calibrateGyro() {

  Serial.println("Kalibrasi MPU6050...");
  Serial.println("Jangan gerakkan robot!");

  long total = 0;

  for (int i = 0; i < 1000; i++) {

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x43);
    Wire.endTransmission(false);

    Wire.requestFrom(MPU_ADDR, 6, true);

    int16_t gx = Wire.read() << 8 | Wire.read();
    int16_t gy = Wire.read() << 8 | Wire.read();
    int16_t gz = Wire.read() << 8 | Wire.read();

    total += gx;

    delay(3);
  }

  gyroOffset = (float)total / 1000.0 / 131.0;

  Serial.print("Gyro Offset: ");
  Serial.println(gyroOffset);

  Serial.println("Kalibrasi selesai!");
}

void motorControl(int leftSpeed, int rightSpeed) {

  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  leftSpeed *= motorLeftDirection;
  rightSpeed *= motorRightDirection;

  if (leftSpeed >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }

  if (rightSpeed >= 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }

  analogWrite(ENA, abs(leftSpeed));
  analogWrite(ENB, abs(rightSpeed));
}

void stopMotor() {

  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void setup() {

  Serial.begin(115200);

  Wire.begin(21, 22);
  Wire.setClock(400000);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotor();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission();

  delay(1000);

  calibrateGyro();

  readMPU();
  angle = accAngle;

  previousTime = micros();

  Serial.println("Self Balancing Robot Ready!");
}

void loop() {

  unsigned long currentTime = micros();

  dt = (currentTime - previousTime) / 1000000.0;
  previousTime = currentTime;

  if (dt <= 0 || dt > 0.05) {
    stopMotor();
    return;
  }

  readMPU();

  gyroRate -= gyroOffset;

  angle = 0.98 * (angle + gyroRate * dt)
        + 0.02 * accAngle;

  if (abs(angle) > 35) {
    stopMotor();
    integral = 0;
    previousError = 0;
    return;
  }

  error = angle - setpoint;

  integral += error * dt;
  integral = constrain(integral, -100.0, 100.0);

  derivative = (error - previousError) / dt;

  output = Kp * error
         + Ki * integral
         + Kd * derivative;

  previousError = error;

  output = constrain(output, -255, 255);

  int motorSpeed = (int)output;

  motorControl(motorSpeed, motorSpeed);

  static unsigned long lastPrint = 0;

  if (millis() - lastPrint >= 100) {

    lastPrint = millis();

    Serial.print("Angle: ");
    Serial.print(angle);

    Serial.print(" | PID: ");
    Serial.print(output);

    Serial.print(" | Error: ");
    Serial.println(error);
  }
}
