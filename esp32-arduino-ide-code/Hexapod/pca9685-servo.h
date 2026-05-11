#ifndef __PCA9685_SERVO_H__
#define __PCA9685_SERVO_H__

  uint16_t usToTicks(int microseconds, float freqHz);
  void writeServoUS(uint8_t idx, uint8_t channel, int microseconds);
  void writeServoAngle(uint8_t idx, uint8_t channel, float angleDeg);
  void PCA9685_Servo_Init();

#endif