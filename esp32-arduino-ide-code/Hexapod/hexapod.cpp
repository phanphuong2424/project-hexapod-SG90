#include "hexapod.h"
#include "hexapod-leg.h"
#include "AppInventor-Bluetooth.h"

float x_robot = 0;
float y_robot = 0;
float z_robot = 0;

float rotate_y = 0;
float rotate_x = 0;
float rotate_z = 0;

int control_bits = 0;

float x_PID[6] = { 0 };
float y_PID[6] = { 0 };
float z_PID[6] = { 0 };

float pos_Led[6][3] = {
  { 56, 74, 0 },  //right leg
  { 56, 0, 0 },
  { 56, -74, 0 },

  { -56, 74, 0 },  // left leg
  { -56, 0, 0 },
  { -56, -74, 0 }
};
float pos_Led_rotate[6][3] = { 0 };

int read_app_data[8] = {0};
hexapod_leg_t Leg_1, Leg_2, Leg_3, Leg_4, Leg_5, Leg_6;

float max_alpha = 17.94;
float min_alpha = -17.94;

void Yaw_Hexapod(float alpha) {
  if(alpha > max_alpha)
    alpha = max_alpha;
  if(alpha < min_alpha)
    alpha = min_alpha;

  float rad_alpha = alpha * PI / 180;
  float x_root[6] = {0};
  float y_root[6] = {0};

  x_root[0] = Leg_1.root_x_base * cos(rad_alpha) - Leg_1.root_y_base * sin(rad_alpha);
  y_root[0] = Leg_1.root_x_base * sin(rad_alpha) + Leg_1.root_y_base * cos(rad_alpha);
  
  x_root[1] = Leg_2.root_x_base * cos(rad_alpha) - Leg_2.root_y_base * sin(rad_alpha);
  y_root[1] = Leg_2.root_x_base * sin(rad_alpha) + Leg_2.root_y_base * cos(rad_alpha);
  
  x_root[2] = Leg_3.root_x_base * cos(rad_alpha) - Leg_3.root_y_base * sin(rad_alpha);
  y_root[2] = Leg_3.root_x_base * sin(rad_alpha) + Leg_3.root_y_base * cos(rad_alpha);
  
  x_root[3] = Leg_4.root_x_base * cos(rad_alpha) - Leg_4.root_y_base * sin(rad_alpha);
  y_root[3] = Leg_4.root_x_base * sin(rad_alpha) + Leg_4.root_y_base * cos(rad_alpha);
  
  x_root[4] = Leg_5.root_x_base * cos(rad_alpha) - Leg_5.root_y_base * sin(rad_alpha);
  y_root[4] = Leg_5.root_x_base * sin(rad_alpha) + Leg_5.root_y_base * cos(rad_alpha);
  
  x_root[5] = Leg_6.root_x_base * cos(rad_alpha) - Leg_6.root_y_base * sin(rad_alpha);
  y_root[5] = Leg_6.root_x_base * sin(rad_alpha) + Leg_6.root_y_base * cos(rad_alpha);

  // Leg_1.root_x = x_root[0];
  // Leg_1.root_y = y_root[0];
  Leg_1.PID_Root(x_root[0], y_root[0], Leg_1.root_z);
  Leg_1.yaw = alpha;


  Leg_2.PID_Root(x_root[1], y_root[1], Leg_2.root_z);
  Leg_2.yaw = alpha;

  Leg_3.PID_Root(x_root[2], y_root[2], Leg_3.root_z);
  Leg_3.yaw = alpha;

  Leg_4.PID_Root(x_root[3], y_root[3], Leg_4.root_z);
  Leg_4.yaw = alpha;

  Leg_5.PID_Root(x_root[4], y_root[4], Leg_5.root_z);
  Leg_5.yaw = alpha;

  Leg_6.PID_Root(x_root[5], y_root[5], Leg_6.root_z);
  Leg_6.yaw = alpha;
}

void Hexapod_Init() {
  Hexapod_Leg_Init();

  Leg_1.Init_Root_pos(56, 74, 10); // x, y, z
  Leg_1.Init_L(77.5, 65.5, 12.5); // L1, L2, L3
  Leg_1.Init_Channel_Servo(15, 14, 13, 0);
  Leg_1.calib_deg(1, 1, 1, -8 , -5 , 7);
  Leg_1.Set_Root_Angel(-45);

  Leg_2.Init_Root_pos(56, 0, 10); // x, y, z
  Leg_2.Init_L(77.5, 65.5, 12.5); // L1, L2, L3
  Leg_2.Init_Channel_Servo(11, 10, 9, 0);
  Leg_2.calib_deg(1, 1, 1, -9, -9 ,6);

  Leg_3.Init_Root_pos(56, -74, 10); // x, y, z
  Leg_3.Init_L(77.5, 65.5, 12.5); // L1, L2, L3
  Leg_3.Init_Channel_Servo(7, 6, 5, 0);
  Leg_3.calib_deg(1, 1, 1, -5 , -10 ,0);

  Leg_4.Init_Root_pos(-56, 74, 10); // x, y, z
  Leg_4.Init_L(77.5, 65.5, 12.5); // L1, L2, L3
  Leg_4.Init_Channel_Servo(0, 1, 2, 1);
  Leg_4.calib_deg(1, 1, 1, 5 , 9 ,5);

  Leg_5.Init_Root_pos(-56, 0, 10); // x, y, z
  Leg_5.Init_L(77.5, 65.5, 12.5); // L1, L2, L3
  Leg_5.Init_Channel_Servo(4, 5, 6, 1);
  Leg_5.calib_deg(1, 1, 1, 5 , 12 ,5);

  Leg_6.Init_Root_pos(-56, -74, 10); // x, y, z
  Leg_6.Init_L(77.5, 65.5, 12.5); // L1, L2, L3
  Leg_6.Init_Channel_Servo(8, 9, 10, 1);
  Leg_6.calib_deg(1, 1, 1, 12 , 10 ,-2);

  // Yaw_Hexapod(-45);
  Leg_1.Move(56 + 40, 74 + 40, -10); 
  Leg_2.Move(56 + 55,  0 +  0, -10);
  Leg_3.Move(56 + 40,-74 - 40, -10);
  
  Leg_4.Move(-56 - 40, 74 + 40, -10);
  Leg_5.Move(-56 - 55, 0  -  0, -10);
  Leg_6.Move(-56 - 40,-74 - 40, -10);
}
int deg = 0;
unsigned long main_loop_circle = 0;
int loop_flag = 0;
unsigned long tick = 0;
float Get_Sin_Wave() { // t là chu kỳ, ví dụ t = 2s
     
  if(loop_flag == 0) {
    loop_flag = 1;
    main_loop_circle = micros();
  }
  else {
    if(micros() - main_loop_circle > 5555) {
      loop_flag = 0;
      deg = (deg + 2) % 360;
      if(deg > 360) {
        deg = 0;
      }
    }
  }
  return (float)deg;
}

float x_move_A = 0;
float y_move_A = 0;
float z_move_A = 0;

float x_move_B = 0;
float y_move_B = 0;
float z_move_B = 0;

float x_err_PID[6];
float y_err_PID[6];
float z_err_PID[6];
float Kp = 0.02;

int flag_walk = 0;

void Hexapod_Run() {

  if(Get_AppInventor_Data(read_app_data)) {
    x_robot = -(read_app_data[1] - 120) / 3;
    y_robot =  (read_app_data[2] - 120) / 3;
    z_robot = - read_app_data[3];

    rotate_y = (read_app_data[4] - 120) * 45 / 80;
    rotate_x = (read_app_data[5] - 120) * 45 / 80;
    rotate_z = (read_app_data[6] - 45)/2;
    control_bits = read_app_data[7];
    flag_walk = control_bits & 0b00000001;
  }
  if(flag_walk) {
    
    float loop_sin = sin(Get_Sin_Wave() * PI / 180.0);
    float loop_cos = cos(Get_Sin_Wave() * PI / 180.0);

    x_move_A = x_robot * loop_cos;
    y_move_A = y_robot * loop_cos;

    x_move_B = -x_robot * loop_cos;
    y_move_B = -y_robot * loop_cos;
    
    float max_magnitude = 26 * 1.4142135624;
    float magnitude = sqrt(x_robot*x_robot + y_robot*y_robot);
    float z_height = 40 * magnitude / max_magnitude;
    if(loop_sin > 0) {
      z_move_A =  z_height * loop_sin;
    }
    else {
      z_move_B = -z_height * loop_sin;
    }
  }
  
  
  // xử lý phần xoay - thử nghiệm
  float R_robot = 70;
  float Max_alpha = sin(-(z_robot + 20) / R_robot) * 180 / 3.14159;

  Max_alpha = Max_alpha * 90 / 100;  // 90% max
  if (Max_alpha < 0) {
    Max_alpha = -Max_alpha;
  }

  float alpha_y = rotate_y;
  float alpha_x = rotate_x;
  float alpha_z = rotate_z;


  if (alpha_y > Max_alpha) {
    alpha_y = Max_alpha;
  }
  if (alpha_x > Max_alpha) {
    alpha_x = Max_alpha;
  }
  if (alpha_y < -Max_alpha) {
    alpha_y = -Max_alpha;
  }
  if (alpha_x < -Max_alpha) {
    alpha_x = -Max_alpha;
  }


  float rad_alpha_y = alpha_y * 3.14159 / 180;
  float rad_alpha_x = alpha_x * 3.14159 / 180;
  float rad_alpha_z = alpha_z * 3.14159 / 180;

  for (int i = 0; i < 6; i++) {
    // roll
    pos_Led_rotate[i][0]  = pos_Led[i][0] - (pos_Led[i][0] * cos(rad_alpha_y) - pos_Led[i][2] * sin(rad_alpha_y));
    pos_Led_rotate[i][1]  = pos_Led[i][1] - pos_Led[i][1];
    pos_Led_rotate[i][2]  = pos_Led[i][0] * sin(rad_alpha_y) + pos_Led[i][2] * cos(rad_alpha_y);
    //pitch
    pos_Led_rotate[i][1]  = pos_Led[i][1] - (pos_Led[i][1] * cos(rad_alpha_x) - pos_Led[i][2] * sin(rad_alpha_x));
    pos_Led_rotate[i][2] += pos_Led[i][1] * sin(rad_alpha_x) + pos_Led[i][2] * cos(rad_alpha_x);

  }

  Yaw_Hexapod(alpha_z);
  
  if(!flag_walk) {// không di chuyển | chuyển động cơ bản
    Leg_1.Move(56 + 40  + x_PID[0],   74 + 40 + y_PID[3],  -10 + z_PID[3]); 
    Leg_2.Move(56 + 55  + x_PID[1],    0 +  0 + y_PID[4],  -10 + z_PID[4]);
    Leg_3.Move(56 + 40  + x_PID[2],  -74 - 40 + y_PID[5],  -10 + z_PID[5]);
    
    Leg_4.Move(-56 - 40 + x_PID[3],   74 + 40 + y_PID[0],  -10 + z_PID[0]);
    Leg_5.Move(-56 - 55 + x_PID[4],   0  -  0 + y_PID[1],  -10 + z_PID[1]);
    Leg_6.Move(-56 - 40 + x_PID[5],  -74 - 40 + y_PID[2],  -10 + z_PID[2]);

    for (int i = 0; i < 6; i++) {
      x_err_PID[i] = (x_robot + pos_Led_rotate[i][0]) - x_PID[i];
      x_PID[i] += x_err_PID[i] * Kp;

      y_err_PID[i] = (y_robot + pos_Led_rotate[i][1]) - y_PID[i];
      y_PID[i] += y_err_PID[i] * Kp;

      z_err_PID[i] = (z_robot + pos_Led_rotate[i][2]) - z_PID[i];
      z_PID[i] += z_err_PID[i] * Kp;
    }
  }
  else { // di chuyển 
    Leg_1.Move(56 + 40  + x_move_A,   74 + 40 + y_move_A,  -10 + z_move_A + z_PID[3]); 
    Leg_2.Move(56 + 55  + x_move_B,    0 +  0 + y_move_B,  -10 + z_move_B + z_PID[4]);
    Leg_3.Move(56 + 40  + x_move_A,  -74 - 40 + y_move_A,  -10 + z_move_A + z_PID[5]);
    
    Leg_4.Move(-56 - 40 + x_move_B,   74 + 40 + y_move_B,  -10 + z_move_B + z_PID[0]);
    Leg_5.Move(-56 - 55 + x_move_A,   0  -  0 + y_move_A,  -10 + z_move_A + z_PID[1]);
    Leg_6.Move(-56 - 40 + x_move_B,  -74 - 40 + y_move_B,  -10 + z_move_B + z_PID[2]);

    for (int i = 0; i < 6; i++) {
      z_err_PID[i] = z_robot - z_PID[i];
      z_PID[i] += z_err_PID[i] * Kp;
    }
  }
}