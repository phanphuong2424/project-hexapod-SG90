#ifndef __HEXAPOD_LEG_H__
#define __HEXAPOD_LEG_H__


  class hexapod_leg_t {
    public:
      float root_x, root_y, root_z;
      float x_pid = 0, y_pid = 0, z_pid = 0;
      float root_x_base, root_y_base, root_z_base;
      float yaw;
      float root_angel = 0;

      float L1, L2, L3;
      float deg_1_err = 0, deg_2_err = 0, deg_3_err = 0;
      float servo1_offset = 0, servo2_offset = 0, servo3_offset = 0;
      int ch1, ch2, ch3;
      int servo_driver_number;

      hexapod_leg_t();
      ~hexapod_leg_t();

      void Init_Root_pos(float x, float y, float z);
      void Init_L(float l1, float l2, float l3);
      void Init_Channel_Servo(int c1, int c2, int c3, int driver_number);
      void calib_deg(float err1, float err2, float err3, float offset1, float offset2, float offset3);
      void Set_Root_Angel(float angel);
      void PID_Root(float x, float y, float z);
      void Move(float x, float y, float z);
  };

  void Hexapod_Leg_Init();
  void Leg_Right(float x, float y, float z, int ch1, int ch2, int ch3, float err_deg_1, float err_deg_2, float err_deg_3, float angel_offset);
  void Leg_Left(float x, float y, float z, int ch1, int ch2, int ch3, float err_deg_1, float err_deg_2, float err_deg_3, float angel_offset);
#endif