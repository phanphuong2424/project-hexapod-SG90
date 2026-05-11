#include "Arduino.h"
#include "hexapod-leg.h"
#include "pca9685-servo.h"
#include "math.h"
hexapod_leg_t::~hexapod_leg_t(){

}
hexapod_leg_t::hexapod_leg_t(){
  
}

void hexapod_leg_t::Init_Root_pos(float x, float y, float z) {
  root_x = x; 
  root_y = y;
  root_z = z;

  root_x_base = x; 
  root_y_base = y;
  root_z_base = z;
}
void hexapod_leg_t::Init_L(float l1, float l2, float l3) {
  L1 = l1;
  L2 = l2;
  L3 = l3;
}
void hexapod_leg_t::Init_Channel_Servo(int c1, int c2, int c3, int driver_number) {
  ch1 = c1;
  ch2 = c2;
  ch3 = c3;
  servo_driver_number = driver_number;
}
void hexapod_leg_t::calib_deg(float err1, float err2, float err3, float offset1, float offset2, float offset3) {
  deg_1_err = err1;
  deg_2_err = err2;
  deg_3_err = err3;

  servo1_offset = offset1;
  servo2_offset = offset2;
  servo3_offset = offset3;
}
void hexapod_leg_t::Set_Root_Angel(float angel) {
  root_angel = angel;
}

void hexapod_leg_t::PID_Root(float x, float y, float z) {
  float x_err;
  float y_err;
  float z_err;

  float Kp = 0.02;

  x_err = x - root_x;
  root_x += x_err*Kp;

  y_err = y - root_y;
  root_y += y_err*Kp;
  
  // z_err = z - root_z;
  // root_z += z_err*Kp;

}


void hexapod_leg_t::Move(float x, float y, float z) {

  float x_rotate = x * cos(root_angel) - y * sin(root_angel);
  float y_rotate = x * sin(root_angel) + y * cos(root_angel);

  float xx = x - root_x;
  float yy = y - root_y;
  float b_term = sqrt(xx*xx + yy*yy); // tính chiều dài hình chiếu chân
  float err = 5.25;
  float b = sqrt(b_term * b_term - err * err) - L3;
  float a = z - root_z;
  float c = sqrt(a * a + b * b);
  
  float term1 = L1 * L1 + L2 * L2 - c * c;
  float term2 = 2 * L1 * L2;
  
  float alpha1 = acos(term1 / term2) * 180 / PI;

  term1 = -L1 * L1 + L2 * L2 + c * c;
  term2 = 2 * L2 * c;
  float beta1 = acos(term1 / term2) * 180 / PI;
  float beta2 = 90 - atan(a / b) * 180 / PI;
  float alpha2 = beta2 - beta1;

  float deg_1, deg_2;
  float deg_3 = atan(xx / yy) * (180 / PI);

  if(servo_driver_number == 0) { // xác dinh chân trái/phải vì cách lắp servo khác nhau 0 = chân phải, 1 = chân trái
    deg_1 = alpha1;
    deg_2 = 180 - alpha2;
  }
  else {
    deg_1 = 180 - alpha1;
    deg_2 = alpha2;
  }

  if(deg_3 < 0) {
    deg_3 = 180 + deg_3;
  }

  if(deg_3 + yaw < 180) {
    deg_3 += yaw;
  }


  writeServoAngle(servo_driver_number, ch1, deg_1 * deg_1_err + servo1_offset);
  writeServoAngle(servo_driver_number, ch2, deg_2 * deg_2_err + servo2_offset);
  writeServoAngle(servo_driver_number, ch3, deg_3 * deg_3_err + servo3_offset);
}


void Hexapod_Leg_Init() {
  PCA9685_Servo_Init();

}
