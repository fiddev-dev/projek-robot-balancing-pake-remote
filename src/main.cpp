// =============================================================
//  Self Balancing Robot + Bluetooth (ESP32 Compatible)
// =============================================================
#include <PID_v1.h>
#include <LMotorController.h>
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include <BluetoothSerial.h>
#include <Wire.h>

#define MIN_ABS_SPEED 20

// =============================================================
// Bluetooth bawaan ESP32
// =============================================================
BluetoothSerial BT;

// =============================================================
// MPU6050
// =============================================================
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

// =============================================================
// PID
// =============================================================
double defaultSetpoint = 176.0;
double setpoint = defaultSetpoint;
double input, output;
double Kp = 75, Ki = 250, Kd = 3.8;
PID pid(&input, &output, &setpoint, Kp, Ki, Kd, DIRECT);

// =============================================================
// Pin Motor (ubah sesuai wiring kamu)
// =============================================================
#define ENA 25
#define IN1 26
#define IN2 27
#define IN3 14
#define IN4 12
#define ENB 13

double motorSpeedFactorLeft = 0.4;
double motorSpeedFactorRight = 0.4;
LMotorController motorController(ENA, IN1, IN2, ENB, IN3, IN4,
                                 motorSpeedFactorLeft, motorSpeedFactorRight);

// =============================================================
// Waktu Bluetooth
// =============================================================
unsigned long lastCommandTime = 0;
const unsigned long timeoutBluetooth = 2000; // 2 detik tanpa input

volatile bool mpuInterrupt = false;
void IRAM_ATTR dmpDataReady() { mpuInterrupt = true; }

// =============================================================
// Setup
// =============================================================
void setup() {
  Serial.begin(115200);
  BT.begin("ESP32_BalanceBot"); // nama perangkat Bluetooth
  Serial.println("Robot Balancing + Bluetooth (ESP32)");

  Wire.begin(21, 22); // SDA=21, SCL=22 (default ESP32)
  Wire.setClock(400000);

  mpu.initialize();
  devStatus = mpu.dmpInitialize();

  // Offset kalibrasi (sesuaikan hasil kalibrasi MPU kamu)
  mpu.setXGyroOffset(0);
  mpu.setYGyroOffset(0);
  mpu.setZGyroOffset(0);
  mpu.setZAccelOffset(0);

  if (devStatus == 0) {
    mpu.setDMPEnabled(true);
    attachInterrupt(digitalPinToInterrupt(15), dmpDataReady, RISING); // gunakan pin 15 untuk interrupt MPU
    dmpReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();
    pid.SetMode(AUTOMATIC);
    pid.SetSampleTime(10);
    pid.SetOutputLimits(-255, 255);
    Serial.println("DMP & PID Ready");
  } else {
    Serial.print("DMP Init gagal (kode ");
    Serial.print(devStatus);
    Serial.println(")");
  }
}

// =============================================================
// Cek Bluetooth
// =============================================================
void checkBluetooth() {
  if (BT.available()) {
    char command = BT.read();
    lastCommandTime = millis();

    Serial.print("Perintah Bluetooth: ");
    Serial.println(command);

    if (command == 'F' || command == 'f') {
      setpoint = 175.0 - 3;
      Serial.println("MAJU");
    } else if (command == 'B' || command == 'b') {
      setpoint = 175.0 + 3;
      Serial.println("MUNDUR");
    } else if (command == 'S' || command == 's') {
      setpoint = 175.0;
      Serial.println("STOP");
    }
  }

  if (millis() - lastCommandTime > timeoutBluetooth) {
    setpoint = defaultSetpoint;
  }
}

// =============================================================
// Loop utama
// =============================================================
void loop() {
  if (!dmpReady) return;

  checkBluetooth();

  while (!mpuInterrupt && fifoCount < packetSize) {
    pid.Compute();
    motorController.move(output, MIN_ABS_SPEED);
  }

  mpuInterrupt = false;
  mpuIntStatus = mpu.getIntStatus();
  fifoCount = mpu.getFIFOCount();

  if ((mpuIntStatus & 0x10) || fifoCount == 1024) {
    mpu.resetFIFO();
    Serial.println("FIFO overflow!");
    return;
  }

  if (mpuIntStatus & 0x02) {
    while (fifoCount < packetSize) fifoCount = mpu.getFIFOCount();
    mpu.getFIFOBytes(fifoBuffer, packetSize);
    fifoCount -= packetSize;

    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

    input = ypr[1] * 180 / M_PI + 180;
  }
}
