#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#include "pca9685-servo.h"

#define PCA1_ADDR 0x40
#define PCA2_ADDR 0x41

Adafruit_PWMServoDriver pca1 = Adafruit_PWMServoDriver(PCA1_ADDR);
Adafruit_PWMServoDriver pca2 = Adafruit_PWMServoDriver(PCA2_ADDR);

Adafruit_PWMServoDriver* PCAs[2] = { &pca1, &pca2 };

// Cấu hình servo
const float SERVO_FREQ = 50.0;  // Hz (servo tiêu chuẩn)
const int SERVO_MIN_US = 500;   // tuỳ servo, có thể 600
const int SERVO_MAX_US = 2500;  // tuỳ servo, có thể 2400

// Đổi micro giây -> tick (0..4095) theo tần số
uint16_t usToTicks(int microseconds, float freqHz) {
  float period_us = 1000000.0f / freqHz;  // 50 Hz -> 20000 µs
  float ticks = (microseconds / period_us) * 4096.0f;
  if (ticks < 0) ticks = 0;
  if (ticks > 4095) ticks = 4095;
  return (uint16_t)(ticks + 0.5f);
}

// Gửi xung µs cho 1 kênh của module idx (0 hoặc 1), channel 0..15
void writeServoUS(uint8_t idx, uint8_t channel, int microseconds) {
  microseconds = constrain(microseconds, SERVO_MIN_US, SERVO_MAX_US);
  uint16_t off = usToTicks(microseconds, SERVO_FREQ);
  PCAs[idx]->setPWM(channel, 0, off);
}

// Gửi theo góc 0..180°
void writeServoAngle(uint8_t idx, uint8_t channel, float angleDeg) {
  angleDeg = constrain(angleDeg, 0.0f, 180.0f);
  int pulse = map((int)angleDeg, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  writeServoUS(idx, channel, pulse);
}

void PCA9685_Servo_Init() {
  // ESP32 DevKit thường SDA=21, SCL=22
  Wire.begin(21, 22, 400000);  // I2C Fast Mode
  pca1.begin();
  pca2.begin();
  pca1.setPWMFreq(SERVO_FREQ);
  pca2.setPWMFreq(SERVO_FREQ);
}

