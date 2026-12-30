#include <Arduino.h>
#include <Wire.h>
#include <FspTimer.h>
#include <Servo.h>

//Servo Pins
const int S_pin = 2;

//Encoder vars
const int L_C1 = 1, L_C2 = 8;
const int R_C1 = 4, R_C2 = 11;
volatile long left_count = 0;
volatile long right_count = 0;

//Motor/L298n Pins
const int ENA = 6, ENB = 9;
const int IN1 = A0, IN2 = A3, IN3 = A2, IN4 = A1;

//MPU6050
const byte mpu_addr = 0x68;
const double acc_scalar = 16384.0; 
const double gyro_scalar  = 131.0;  

//wheel setup stuff yk
const bool abs_left = true;
const bool abs_right = false;

const double wheel_diameter = 2.375; //inches eww imperial
const double circumference = PI * wheel_diameter;
float count_per_rev = 0;

volatile long leftCount = 0;
volatile long rightCount = 0;

//wtf is this
const int8_t QEM[16] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};

//objects
FspTimer encTimer;
Servo steerServo;

//Servo limits
const int SERVO_CENTER = 45;
const int SERVO_MIN = 25;
const int SERVO_MAX = 60;
const int STEER_DIR = -1;   // set to -1 if it steers the wrong way

const int DRIVE_SPEED = 255;

//heading PID (target angle = 0)
float Kp = 1.0;
float Ki = 0.0;
float Kd = 0.1;
float integral = 0;
unsigned long lastPidTime = 0;
const unsigned long PID_INTERVAL = 20; //ms
unsigned long lastPrintTime = 0;

//gyro angle
float gyroAngle = 0;
float gyroRate = 0;
float gyroBias = 0;
unsigned long lastGyroTime = 0;

bool readGyroZ(float &gz)
{
  Wire.beginTransmission(mpu_addr);
  Wire.write(0x47);
  Wire.endTransmission(false);
  if (Wire.requestFrom((byte)mpu_addr, (byte)2) != 2) return false;
  byte hi = Wire.read();
  byte lo = Wire.read();
  int16_t raw = (hi << 8) | lo;
  gz = raw / gyro_scalar;
  return true;
}

void calibrateGyro()
{
  float sum = 0, gz;
  int good = 0;
  for (int i = 0; i < 500; i++) {
    if (readGyroZ(gz)) { sum += gz; good++; }
    delay(3);
  }
  if (good > 0) gyroBias = sum / good;
  else Serial.println("MPU6050 not responding");
}

void updateGyro()
{
  unsigned long now = micros();
  if (now - lastGyroTime < 5000) return;
  float dt = (now - lastGyroTime) / 1000000.0;
  lastGyroTime = now;

  float gz;
  if (readGyroZ(gz)) {
    gyroRate = gz - gyroBias;
    gyroAngle += gyroRate * dt;
  }
}

void encoderTick(timer_callback_args_t *)
{
  //encoder stuff idk what it does
  static uint8_t lastL = 0, lastR = 0;

  uint8_t l = (digitalRead(L_C1) << 1) | digitalRead(L_C2);
  uint8_t r = (digitalRead(R_C1) << 1) | digitalRead(R_C2);

  if (l != lastL) { leftCount  += QEM[(lastL << 2) | l]; lastL = l; }
  if (r != lastR) { rightCount += QEM[(lastR << 2) | r]; lastR = r; }
}

bool startEncoderTimer(float rateHz)
{
  //encoder stuff idk what it does
  uint8_t timerType = GPT_TIMER;
  int8_t ch = FspTimer::get_available_timer(timerType);
  if (ch < 0) return false;
  encTimer.begin(TIMER_MODE_PERIODIC, timerType, ch, rateHz, 0.0f, encoderTick);
  encTimer.setup_overflow_irq();
  encTimer.open();
  encTimer.start();
  return true;
}

void setMotor(int en, int inA, int inB, int speed)
{
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    digitalWrite(inA, HIGH); digitalWrite(inB, LOW);
  } else if (speed < 0) {
    digitalWrite(inA, LOW);  digitalWrite(inB, HIGH);
  } else {
    digitalWrite(inA, LOW);  digitalWrite(inB, LOW);
  }
  analogWrite(en, abs(speed));
}

void setMotors(int left, int right)
{
  setMotor(ENA, IN1, IN2, left);
  setMotor(ENB, IN3, IN4, right);
}

void getCounts(long &l, long &r)
{
  noInterrupts();
  l = leftCount;
  r = rightCount;
  interrupts();
}

void getCountsSigned(long &l, long &r)
{
  getCounts(l, r);
  if (abs_left)  l = -l;
  if (abs_right) r = -r;
}

void updateSteering()
{
  unsigned long now = millis();
  if (now - lastPidTime < PID_INTERVAL) return;
  float dt = (now - lastPidTime) / 1000.0;
  lastPidTime = now;

  integral += gyroAngle * dt;
  integral = constrain(integral, -50, 50);

  float output = Kp * gyroAngle + Ki * integral + Kd * gyroRate;
  int angle = SERVO_CENTER + (int)lroundf(STEER_DIR * output);
  angle = constrain(angle, SERVO_MIN, SERVO_MAX);
  steerServo.write(angle);

  if (now - lastPrintTime >= 200) {
    lastPrintTime = now;
    long l, r;
    getCountsSigned(l, r);
    Serial.print("L: "); Serial.print(l);
    Serial.print("  R: "); Serial.print(r);
    Serial.print("  err: "); Serial.print((float)(l - r));
    Serial.print("  out: "); Serial.print(output);
    Serial.print("  servo: "); Serial.print(angle);
    Serial.print("  angle: "); Serial.println(gyroAngle);
  }
}

void setup() 
{
  Serial.begin(115200); //channel

  Wire.begin();
  Wire.beginTransmission(mpu_addr);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);
  delay(100);

  //pin seutp
  pinMode(L_C1, INPUT_PULLUP); pinMode(L_C2, INPUT_PULLUP);
  pinMode(R_C1, INPUT_PULLUP); pinMode(R_C2, INPUT_PULLUP);

  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  steerServo.attach(S_pin);
  steerServo.write(SERVO_CENTER);

  calibrateGyro();
  startEncoderTimer(20000.0f);

  setMotors(DRIVE_SPEED, DRIVE_SPEED);
  lastPidTime = millis();
  lastGyroTime = micros();
}

void loop() 
{
  updateSteering();
}