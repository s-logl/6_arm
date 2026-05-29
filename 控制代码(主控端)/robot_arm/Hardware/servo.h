#ifndef __SERVO_H__
#define __SERVO_H__

#include "main.h"
#include "tim.h"
#include "openmv.h"

//extern double pulse_1;
//extern double pulse_2;
//extern double pulse_3;
//extern double pulse_4;
//extern double pulse_5;
//extern double pulse_6;

//extern double target_angle_1;
//extern double target_angle_2;
//extern double target_angle_3;
//extern double target_angle_4;
//extern double target_angle_5;
//extern double target_angle_6;

//extern double now_angle_1;
//extern double now_angle_2;
//extern double now_angle_3;
//extern double now_angle_4;
//extern double now_angle_5;
//extern double now_angle_6;

//extern double pi;


void robot_arm_init(void);
void angle_to_pulse(double angle_1,double angle_2,double angle_3,double angle_4,double angle_5,double angle_6);
void pwm_out(double angle_1, double angle_2, double angle_3, double angle_4, double angle_5,  double angle_6);
void servo_angle_calculate(float target_x, float target_y, float target_z);
void servo_reset_begin(void);
void smooth_servo_control(double target_angle_1, double target_angle_2, double target_angle_3,double target_angle_4);

void catch_box(void);
void task_blue(void);
void task_green(void);

//void servo_angle_calculate_1(float target_x, float target_y, float target_z);
//void robot_arm_init_1(void);
//void angle_to_pulse_1(double angle_1, double angle_2, double angle_3, double angle_4, double angle_5, double angle_6);
//void pwm_out_1(double angle_1, double angle_2, double angle_3, double angle_4, double angle_5, double angle_6);
//void smooth_servo_control_1(double target_angle_1, double target_angle_2, double target_angle_3, double target_angle_4) ;
//void catch_box_1(void);
//void task_blue_1(void);
//void task_green_1(void);

extern const double PI_VAL; 

// --- 脉冲值声明 ---
extern double pulse_1, pulse_2, pulse_3, pulse_4, pulse_5, pulse_6;

// --- 目标角度声明 ---
extern double target_angle_1, target_angle_2, target_angle_3;
extern double target_angle_4, target_angle_5, target_angle_6;

// --- 当前角度声明 ---
extern double now_angle_1, now_angle_2, now_angle_3;
extern double now_angle_4, now_angle_5, now_angle_6;

// --- 【眼随手】当前空间物理绝对坐标声明 ---
extern float current_x_cm;
extern float current_y_cm;
extern float current_z_cm;

// --- 函数原型声明 ---
void robot_arm_init_1(void);
void servo_reset_begin_1(void);
void servo_angle_calculate_1(float target_x, float target_y, float target_z);
void angle_to_pulse_1(double angle_1, double angle_2, double angle_3, double angle_4, double angle_5, double angle_6);
void pwm_out_1(double angle_1, double angle_2, double angle_3, double angle_4, double angle_5, double angle_6);
void smooth_servo_control_1(double t_angle_1, double t_angle_2, double t_angle_3, double t_angle_4);

// --- 视觉任务函数声明 ---
uint8_t visual_servo_align_1(float pixel_err_x, float pixel_err_y);
void catch_box_1(void);
void task_blue_1(void);
void task_green_1(void);

#endif
