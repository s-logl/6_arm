//#include "servo.h"                  // Device header

//double pulse_1;
//double pulse_2;
//double pulse_3;
//double pulse_4;
//double pulse_5;
//double pulse_6;

///* 姿态解算后每个舵机转的角度 */
//double target_angle_1;
//double target_angle_2;
//double target_angle_3;
//double target_angle_4;
//double target_angle_5;
//double target_angle_6;

///* 当前舵机所处的角度 */
//double now_angle_1;
//double now_angle_2;
//double now_angle_3;
//double now_angle_4;
//double now_angle_5;
//double now_angle_6;

//double pi = 3.1415927;






#include "servo.h"
#include "math.h"
#include "servoc.h"
// 引入外部的定时器句柄，用于 PWM 输出 (请根据你的实际工程修改 htim2/htim3)
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;

// --- 变量的真正定义与初始化 ---
const double PI_VAL = 3.1415927;
const double PI = 3.1415927;
// 脉冲初值赋为 1500 (通常对应舵机的中位)
double pulse_1 = 1500, pulse_2 = 1500, pulse_3 = 1500;
double pulse_4 = 1500, pulse_5 = 1500, pulse_6 = 1500;

// 目标角度初始化
double target_angle_1 = 90, target_angle_2 = 0, target_angle_3 = 0;
double target_angle_4 = 0, target_angle_5 = 0, target_angle_6 = -90;

// 当前角度初始化 (复位姿态，爪子张开)
double now_angle_1 = 90, now_angle_2 = 0, now_angle_3 = 0;
double now_angle_4 = 0, now_angle_5 = 0, now_angle_6 = -90;

// 【眼随手新增】当前空间物理坐标初始化
// 初始状态停留在半空中寻找目标，Y轴推出去一段距离，防止抓取死锁
float current_x_cm = 0.0f;
float current_y_cm = 35.5f; 
float current_z_cm = 0.3f; 







/**
  * @brief  根据目标位置，计算机械臂的各个关节角度
  * @param  target_x 目标点的 x 坐标
  * @param  target_y 目标点的 y 坐标
  * @param  target_z 目标点的 z 坐标
  *         This parameter can be a value of @ref target_x, target_y, target_z 均为浮点型
  * @retval 无返回值，但计算出的关节角度会被存储在全局变量 target_angle_1, target_angle_2, target_angle_3, target_angle_4 中
  * @note   该函数假设机械臂的底座在原点，目标点不应超出机械臂的运动范围。target_y 被限制在 3 到 20 之间，以避免机械臂超出工作空间
  */
void servo_angle_calculate(float target_x, float target_y, float target_z)
{
    if (target_y >= 20)
        target_y = 20;
    else if(target_y <= 3)
        target_y = 3;

    // 初始化机械臂的参数，定义各段机械臂的长度
    float len_1, len_2, len_3, len_4;   // len_1为底部高度，len_2, len_3, len_4为机械臂各段的长度
    float j1, j2, j3, j4;               // 关节角度 j1为底部旋转角度，j2, j3, j4为各机械臂关节角度
    float L, H, bottom_r;               // L为水平投影长度，H为垂直高度，bottom_r为底部半径
																				// L =	a2*sin(j2) + a3*sin(j2 + j3);H = a2*cos(j2) + a3*cos(j2 + j3); P为底部圆盘半径R
    float j_sum;                        // j2, j3, j4之和
    float len, high;                    // 目标位置的总长度和高度
    float cos_j3, sin_j3;               // 关节3的余弦和正弦值，用来简化计算
    float cos_j2, sin_j2;               // 关节2的余弦和正弦值，用来简化计算
    float k1, k2;                       // 中间变量，用于计算关节2角度
    int i;                              // 迭代变量，用于遍历角度范围
    float n, m;                         // n为有效解的数量，m为选取的解的中间值

    n = 0;
    m = 0;

    // 输入初始值
    bottom_r = 0.50;    // 底部圆盘的半径 8 cm
    len_1 = 11.00;       // 底部高度8.5cm
    len_2 = 10.50;      // 机械臂的第一段长度10.5cm
    len_3 = 14.50;      // 机械臂的第二段长度10cm
    len_4 = 15.00;      // 机械臂的末端长度16.0cm

    // 计算底部旋转角度j1，根据target_x和target_y决定旋转角度
    if (target_x == 0)
        j1 = 90;  // 如果水平距离为0，机械臂不需要旋转
    else
        // 使用反正切函数atan计算角度，并将弧度转换为角度
        j1 = 90 - atan(target_x / (target_y + bottom_r)) * 57.3;

    // 第一遍循环，计算所有可能的关节角度组合
    for (i = 0; i <= 180; i++)
    {
        j_sum = 3.1415927 * i / 180; // 将角度从0度到180度转换为弧度制

        len = sqrt((target_y + bottom_r) * (target_y + bottom_r) + target_x * target_x); // 计算目标点到原点的水平距离
        high = target_z; 

        L = len - len_4 * sin(j_sum); 
        H = high - len_4 * cos(j_sum) - len_1; 

        // 使用余弦定理计算关节3的角度
        cos_j3 = ((L * L) + (H * H) - ((len_2) * (len_2)) - ((len_3) * (len_3))) / (2 * (len_2) * (len_3));
        sin_j3 = sqrt(1 - (cos_j3) * (cos_j3)); // 计算sin(j3)

        j3 = atan(sin_j3 / cos_j3) * 57.3; // 关节3的角度

        // 使用几何关系计算关节2的角度
        k2 = len_3 * sin(j3 / 57.3);
        k1 = len_2 + len_3 * cos(j3 / 57.3);

        cos_j2 = (k2 * L + k1 * H) / (k1 * k1 + k2 * k2); // 计算关节2角度的余弦
        sin_j2 = sqrt(1 - (cos_j2) * (cos_j2)); // 计算sin(j2)

        j2 = atan(sin_j2 / cos_j2) * 57.3; // 关节2的角度
        j4 = j_sum * 57.3 - j2 - j3; // 关节4的角度

        // 确保计算出来的角度在有效范围内
        if (j2 >= 0 && j3 >= 0 && j4 >= -90 && j2 <= 180 && j3 <= 180 && j4 <= 90)
        {
            n++; // 记录有效解的数量
        }
    }

    // 第二遍循环，寻找最接近中间的解
    for (i = 0; i <= 180; i++)
    {
        j_sum = 3.1415927 * i / 180; // 继续使用弧度制

        len = sqrt((target_y + bottom_r) * (target_y + bottom_r) + target_x * target_x); // 重新计算水平距离
        high = target_z; // 目标深度

        L = len - len_4 * sin(j_sum); // 水平投影长度
        H = high - len_4 * cos(j_sum) - len_1; // 垂直高度

        // 重新计算关节3的余弦和正弦值
        cos_j3 = ((L * L) + (H * H) - ((len_2) * (len_2)) - ((len_3) * (len_3))) / (2 * (len_2) * (len_3));
        sin_j3 = sqrt(1 - (cos_j3) * (cos_j3)); // sin(j3)

        j3 = atan(sin_j3 / cos_j3) * 57.3; // 关节3的角度

        k2 = len_3 * sin(j3 / 57.3);
			
        k1 = len_2 + len_3 * cos(j3 / 57.3);

        cos_j2 = (k2 * L + k1 * H) / (k1 * k1 + k2 * k2); // 计算关节2角度
        sin_j2 = sqrt(1 - (cos_j2) * (cos_j2)); // sin(j2)

        j2 = atan(sin_j2 / cos_j2) * 57.3; // 关节2角度
        j4 = j_sum * 57.3 - j2 - j3; // 关节4角度

        // 确保角度在有效范围内
        if (j2 >= 0 && j3 >= 0 && j4 >= -90 && j2 <= 180 && j3 <= 180 && j4 <= 90)
        {
            m++; // 记录中间解的数量
            if (m == n / 2 || m == (n + 1) / 2) // 找到中间解
                break;
        }
    }

    // 输出计算得到的各个关节角度
    target_angle_1 = j1; // 关节1角度
    target_angle_2 = j2; // 关节2角度
    target_angle_3 = j3; // 关节3角度
    target_angle_4 = j4; // 关节4角度

    // 输出坐标和角度，便于调试
    //printf("center_x: %f\r\n center_y: %f\r\n taret_angle_1: %f\r\n taret_angle_2: %f\r\n taret_angle_3: %f\r\n taret_angle_4: %f\r\n",
    //       target_x, target_y, j1, j2, j3, j4);
}

/**
  * @brief  开启PWM输出
  * @param  None
  * @retval None
	*	@note 	None
  */
void robot_arm_init(void)
{
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_4);
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_2);
}


/**
  * @brief  将角度转换为对应的脉冲
  * @param  angle
  *   This parameter can be a value of @ref -90 ~ 90.
  * @retval None
	*	@note 
	*	      注意每个舵机的旋转范围	     
	*	      根据安装位置,自行调节			      
  */
void angle_to_pulse(double angle_1,double angle_2,double angle_3,double angle_4,double angle_5,double angle_6)
{
	pulse_1 = (angle_1+10) *2000/180+500;// 0~180°
	pulse_2 = (angle_2+90)*2000/180+500;// -90~90°
	pulse_3 = (angle_3+90)*2000/180+500; // -90~90°
	pulse_4 = (angle_4+90)*2000/180+500; // -90~90°
	pulse_5 = (angle_5+90)*2000/180+500; // -90~90°
	pulse_6 = (angle_6+90)*2000/180+500; // -90~90°
}

/**
  * @brief  底层PWM输出
  * @param  舵机目标角度
  *   angle_1 parameter can be a value of @ref 0 ~ 180.
  *   other   parameter can be a value of @ref -90 ~ 90.
  * @retval None
	*	@note 
	*			舵机控制频率为50Hz，周期为20ms，PSC = 72 - 1，ARR = 200 - 1，f = 72MHz /( PSC + 1 )( ARR +1 )
	*			占空比 = pulse / ARR
	*			当高电平时间为0.5ms时，舵机角度为0度
	*			当高电平时间为1.5ms时，舵机角度为90度
	*			当高电平时间为2.5ms时，舵机角度为180度
	*/
void pwm_out(double angle_1, double angle_2, double angle_3, double angle_4, double angle_5,  double angle_6)
{
	angle_to_pulse(angle_1,angle_2,angle_3,angle_4,angle_5,angle_6);
	
	if(pulse_1 != NULL)
	{
		__HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_1, pulse_1);
	}
	if(pulse_2 != NULL)
	{
		__HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_2, pulse_2);
	}
	if(pulse_3 != NULL)
	{
		__HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_3, pulse_3);
	}
	if(pulse_4 != NULL)
	{
		__HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_4, pulse_4);
	}
	if(pulse_5 != NULL)
	{
		__HAL_TIM_SetCompare(&htim3, TIM_CHANNEL_1, pulse_5);
	}
	if(pulse_6 != NULL)
	{
		__HAL_TIM_SetCompare(&htim3, TIM_CHANNEL_2, pulse_6);
	}
}

/**
  * @brief  系统复位
  * @param  None
  * @retval None
	*/
void servo_reset_begin(void)
{
    now_angle_1 = 90;
    now_angle_2 = 0;
    now_angle_3 = 0;
    now_angle_4 = 0;
    now_angle_5 = 0;
    now_angle_6 = -65;
    smooth_servo_control(90,45,45,0);
    //smooth_servo_control(0,45,45,0);
}


/**
  * @brief  让舵机平稳的移动到目标位置,提高抓取的概率,避免损伤舵机
  * @param  舵机目标角度
  *   angle_1 parameter can be a value of @ref 0 ~ 180.
  *   other   parameter can be a value of @ref -90 ~ 90.
  * @retval None
	*/
void smooth_servo_control(double target_angle_1, double target_angle_2, double target_angle_3,double target_angle_4) 
{
    double current_angles[4] = {now_angle_1, now_angle_2, now_angle_3, now_angle_4};
    double angle_increment = 1.0; // 设置每次调整的角度增量
    uint8_t all_reached = 0; // 标志位，初始为未到达

    while (all_reached == 0)
		{
        all_reached = 1; // 假设所有舵机都已到达目标角度

        for (int i = 0; i < 4; i++)
				{
            double target_angle = 0;
            switch (i) 
						{
                case 0: target_angle = target_angle_1; break;
                case 1: target_angle = target_angle_2; break;
                case 2: target_angle = target_angle_3; break;
                case 3: target_angle = target_angle_4; break;
            }

            // 计算当前舵机与目标舵机之间的误差
            double error = target_angle - current_angles[i];
            if (fabs(error) > angle_increment)
						{
                // 逐步调整舵机角度
                current_angles[i] += (error > 0) ? angle_increment : -angle_increment;
                all_reached = 0; // 标记为未到达目标角度
            }
						else 
						{
                // 如果误差小于增量，则直接到达目标角度
                current_angles[i] = target_angle;
            }
        }
        // 输出当前舵机的角度
        pwm_out(current_angles[0], current_angles[1], current_angles[2], current_angles[3],0,now_angle_6);
        HAL_Delay(20); // 延时，给予舵机时间移动
    }
		pwm_out(current_angles[0], current_angles[1], current_angles[2], current_angles[3],0,now_angle_6);
		now_angle_1 = current_angles[0];
    now_angle_2 = current_angles[1];
    now_angle_3 = current_angles[2];
    now_angle_4 = current_angles[3];
		HAL_Delay(500);
}


/**
  * @brief  抓取(只是夹住目标)
  * @param  None
  * @retval None
	*/
void catch_box(void)
{
  coordinate_transformation(center_x,center_y);
  if ((center_y_cm <= 8) || (center_y_cm >= 16) || (center_x_cm <= -3.0))
  {
    center_y_cm += 3.5;
  }
  else
  {
    center_y_cm += 3;
  }
  servo_angle_calculate(center_x_cm,center_y_cm,2); // 姿态解算
  smooth_servo_control(target_angle_1,target_angle_2,target_angle_3,target_angle_4); //
}

/**
  * @brief  抓取 并 搬运 蓝色物体
  * @param  None
  * @retval None
	*/
void task_blue(void)
{
  catch_box();
  pwm_out(170,45,45,0,0,-10);  // 转到收纳筐上方
  HAL_Delay(1000);
  pwm_out(170,45,45,45,0,-10); // 转到收纳筐上方
  HAL_Delay(1000);
  pwm_out(170,45,45,45,0,-90); // 放下
  HAL_Delay(1000);
}

/**
  * @brief  抓取 并 搬运 绿色物体
  * @param  None
  * @retval None
	*/
void task_green(void)
{
  catch_box();
  pwm_out(150,45,45,0,0,-10); // 转到收纳筐上方
  HAL_Delay(1000);
  pwm_out(150,45,45,0,0,-90); // 放下
  HAL_Delay(1000);
}









 

/**
  * @brief  开启PWM输出
  */
void robot_arm_init_1(void)
{
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
}

/**
  * @brief  根据目标位置，计算机械臂的各个关节角度 (逆运动学优化版)
  */
//void servo_angle_calculate_1(float target_x, float target_y, float target_z)
//{
//    // 限制 Y 轴范围，防止机械臂超出工作空间
//    if (target_y >= 20.0f) target_y = 20.0f;
//    else if (target_y <= 5.0f) target_y = 5.0f; 

//    // 限制 X 轴范围
//    if (target_x >= 15.0f) target_x = 15.0f;
//    else if (target_x <= -15.0f) target_x = -15.0f;

//    // STM32 硬件参数 (单位: cm)
//    float bottom_r = 0.50f;   // 底部圆盘偏置
//    float len_0 = 9.00f;     // 底部高度
//    float len_1 = 10.50f;     // 第一段臂长
//    float len_2 = 14.50f;     // 第二段臂长
//    float len_3 = 15.00f;     // 末端臂长

//    float best_j1 = 90.0f, best_j2 = 90.0f, best_j3 = 0.0f, best_j4 = 0.0f;
//    int flag = 0;

//    // 计算底部旋转角度 j1
////    if (target_x == 0) {
////        best_j1 = 90.0f;
////    } else {
////        best_j1 = 90.0f - atan(target_x / (target_y + bottom_r)) * 180.0f / PI_VAL;
////    }
//		if (fabs(target_x) < 0.001f) {
//    best_j1 = 90.0f;
//		} else {
//    float denom = target_y + bottom_r;
//    if (fabs(denom) < 0.001f) denom = 0.001f;  // 防止除零
//    best_j1 = 90.0f - atan(target_x / denom) * 180.0f / PI_VAL;
//		}

//    float y_len = sqrt((target_y + bottom_r) * (target_y + bottom_r) + target_x * target_x);
//    float z_len = target_z;

//    // 逆向遍历提升性能：找到第一个合法解即跳出
//    for (int alpha = -136; alpha <= 0; alpha++)
//    {
//        float Alpha_rad = alpha * PI_VAL / 180.0f;
//        
//        float y_p = y_len - len_3 * cos(Alpha_rad);
//        float z_p = z_len - len_0 - len_3 * sin(Alpha_rad);

//        if (z_p < -len_0) continue; 
//        if (sqrt(y_p * y_p + z_p * z_p) > (len_1 + len_2)) continue;

//        float inner_acos1 = y_p / sqrt(y_p * y_p + z_p * z_p);
//        float ccc = acos(inner_acos1);
//        
//        float bbb = (y_p * y_p + z_p * z_p + len_1 * len_1 - len_2 * len_2) / (2.0f * len_1 * sqrt(y_p * y_p + z_p * z_p));
//        if (bbb > 1.0f || bbb < -1.0f) continue;

//        float zf_flag = (z_p < 0.0f) ? -1.0f : 1.0f;

//        float theta_j2 = ccc * zf_flag + acos(bbb);
//        theta_j2 = theta_j2 * 180.0f / PI_VAL;
//        if (theta_j2 > 180.0f || theta_j2 < 0.0f) continue;

//        float aaa = -(y_p * y_p + z_p * z_p - len_1 * len_1 - len_2 * len_2) / (2.0f * len_1 * len_2);
//        if (aaa > 1.0f || aaa < -1.0f) continue;

//        float theta_j3 = acos(aaa);
//        theta_j3 = 180.0f - theta_j3 * 180.0f / PI_VAL;
//        if (theta_j3 > 135.0f || theta_j3 < -135.0f) continue;

//        float theta_j4 = alpha - theta_j2 + theta_j3;
//        if (theta_j4 > 90.0f || theta_j4 < -90.0f) continue; 

//        // 记录最佳参数并跳出循环
//        best_j2 = theta_j2;
//        best_j3 = theta_j3;
//        best_j4 = theta_j4;
//        flag = 1;
//        break; 
//    }

//    if (flag) 
//    {
//        target_angle_1 = best_j1;
//        target_angle_2 = best_j2;
//        target_angle_3 = best_j3;
//        target_angle_4 = best_j4;
//    }
//}


void servo_angle_calculate_1(float target_x, float target_y, float target_z)
{
    float bottom_r = 0.50f;   // 底部圆盘偏置 (中心轴到发力面的偏移)
    float len_0 = 9.00f;      // 底部高度
    float len_1 = 10.50f;     // 第一段臂长 (大臂)
    float len_2 = 14.50f;     // 第二段臂长 (小臂)
    float len_3 = 15.00f;     // 末端臂长

    float j1, j2, j3, j4;
    float aaa, bbb, ccc;
    float x = target_x; 
    float y = target_y;
    float z = target_z;
    int zf_flag;

    // 1. 计算底座旋转角度 j1 
    if (x == 0 && y == 0) {
        j1 = 0.0f;
    } else {
        j1 = atan2(x, y) * 180.0f / PI;
    }

    // 2. 计算水平投影距离 r
    float r_base = sqrt(x * x + y * y); 
    float r = r_base; 
    if (r_base > bottom_r) {
        // r = sqrt(r_base * r_base - bottom_r * bottom_r); 
    }

    // 3. 转换到 2D 平面计算（Alpha = 0，公式大幅简化，无需计算 sin 和 cos）
    float new_y = r - len_3;
    float new_z = z - len_0;

    // 4. 工作空间范围检查 (出错直接 return 提前退出，不更新全局角度)
    if (new_z < -len_0) return; // 目标点太低
    float dist_sq = new_y * new_y + new_z * new_z;
    if (dist_sq > (len_1 + len_2) * (len_1 + len_2)) return; // 目标点太远够不着

    // 5. 计算肩部角度 j2 
    ccc = acos(new_y / sqrt(dist_sq));
    bbb = (dist_sq + len_1 * len_1 - len_2 * len_2) / (2 * len_1 * sqrt(dist_sq));
    
    if (bbb > 1.0f || bbb < -1.0f) return; // 几何死锁
    
    zf_flag = (new_z < 0) ? -1 : 1;
    float theta5_raw = ccc * zf_flag + acos(bbb);
    float theta5_deg = theta5_raw * 180.0f / PI;

    // 【竖直向上为 0 度】逻辑
    j2 = theta5_deg - 90.0f;

    // 6. 计算肘部角度 j3 
    aaa = -(dist_sq - len_1 * len_1 - len_2 * len_2) / (2 * len_1 * len_2);
    if (aaa > 1.0f || aaa < -1.0f) return; // 几何死锁
    
    float theta4_raw = acos(aaa);
    // 【完全伸直时为 0 度】逻辑
    j3 = 180.0f - (theta4_raw * 180.0f / PI);

    // 7. 计算腕部角度 j4 (Alpha = 0)
    j4 = 0.0f - theta5_deg + j3;

    // 8. 物理限位检查 (防碰撞)
    if (j2 > 180.0f || j2 < -180.0f) return;
    if (j3 > 135.0f || j3 < -135.0f) return;
    if (j4 > 90.0f  || j4 < -90.0f)  return;

    // 9. 输出结果
    target_angle_1 = j1;
    target_angle_2 = j2;
    target_angle_3 = j3;
    target_angle_4 = j4;
}

/**
  * @brief  将角度转换为对应的脉冲
  */
void angle_to_pulse_1(double angle_1, double angle_2, double angle_3, double angle_4, double angle_5, double angle_6)
{
    pulse_1 = (angle_1 + 10) * 2000 / 180 + 500; 
    pulse_2 = (angle_2 + 90) * 2000 / 180 + 500;
    pulse_3 = (angle_3 + 90) * 3000 / 180+500;
    pulse_4 = (angle_4 + 90) * 2000 / 180 + 500; 
    pulse_5 = (angle_5 + 90) * 2000 / 180 + 500; 
    pulse_6 = (angle_6 + 90) * 2000 / 180 + 500; 
}

/**
  * @brief  底层PWM输出
  */
void pwm_out_1(double angle_1, double angle_2, double angle_3, double angle_4, double angle_5, double angle_6)
{
    angle_to_pulse_1(angle_1, angle_2, angle_3, angle_4, angle_5, angle_6);
    
    if (pulse_1 >= 500 && pulse_1 <= 2500) __HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_1, (uint32_t)pulse_1);
    if (pulse_2 >= 500 && pulse_2 <= 2500) __HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_2, (uint32_t)pulse_2);
    if (pulse_3 >= 500 && pulse_3 <= 2500) __HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_3, (uint32_t)pulse_3);
    if (pulse_4 >= 500 && pulse_4 <= 2500) __HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_4, (uint32_t)pulse_4);
    if (pulse_5 >= 500 && pulse_5 <= 2500) __HAL_TIM_SetCompare(&htim3, TIM_CHANNEL_1, (uint32_t)pulse_5);
    if (pulse_6 >= 500 && pulse_6 <= 2500) __HAL_TIM_SetCompare(&htim3, TIM_CHANNEL_2, (uint32_t)pulse_6);
}

/**
  * @brief  系统复位
  */
void servo_reset_begin_1(void)
{
    now_angle_1 = 90;
    now_angle_2 = 0;
    now_angle_3 = 0;
    now_angle_4 = 0;
    now_angle_5 = 0;
    now_angle_6 = -65; // 复位时爪子张开
    
    current_x_cm = 0.0f;
    current_y_cm = 25.0f; 
    current_z_cm = 11.0f;
    
    smooth_servo_control_1(90, 0, 90, 45); 
}

/**
  * @brief  让舵机平稳移动 (包含误差消除)
  */
void smooth_servo_control_1(double t_angle_1, double t_angle_2, double t_angle_3, double t_angle_4) 
{
    double current_angles[4] = {now_angle_1, now_angle_2, now_angle_3, now_angle_4};
    double angle_increment = 1.0; 
    uint8_t all_reached = 0; 

    while (all_reached == 0)
    {
        all_reached = 1; 
        for (int i = 0; i < 4; i++)
        {
            double target_angle = 0;
            switch (i) 
            {
                case 0: target_angle = t_angle_1; break;
                case 1: target_angle = t_angle_2; break;
                case 2: target_angle = t_angle_3; break;
                case 3: target_angle = t_angle_4; break;
            }

            double error = target_angle - current_angles[i];
            if (fabs(error) > angle_increment)
            {
                current_angles[i] += (error > 0) ? angle_increment : -angle_increment;
                all_reached = 0; 
            }
            else 
            {
                current_angles[i] = target_angle; 
            }
        }
        
        pwm_out_1(current_angles[0], current_angles[1], current_angles[2], current_angles[3], now_angle_5, now_angle_6);
        HAL_Delay(15); 
    }
    
    now_angle_1 = current_angles[0];
    now_angle_2 = current_angles[1];
    now_angle_3 = current_angles[2];
    now_angle_4 = current_angles[3];
}

/**
  * @brief 【眼随手动】视觉微调对准函数 (P 控制)
  * @param pixel_err_x OpenMV传来的 X轴像素偏差 (目标物中心 - 画面中心)
  * @param pixel_err_y OpenMV传来的 Y轴像素偏差
  * @retval 1：已对准中心  0：未对准，正在调整
  */
uint8_t visual_servo_align_1(float pixel_err_x, float pixel_err_y)
{
    // 比例系数 Kp (建议：如果画面抖动就调小，如果逼近太慢就调大)
    float Kp_x = 0.02f; 
    float Kp_y = 0.02f; 
    
    // 容差死区设定 (例如偏差小于 5 个像素认为对准完毕)
    if (fabs(pixel_err_x) <= 7.0f && fabs(pixel_err_y) <= 7.0f) {
        return 1; // 对准成功
    }
		float step_x = pixel_err_x * Kp_x;
    float step_y = pixel_err_y * Kp_y;
		if (step_x >  1.0f) step_x =  1.0f;
    if (step_x < -1.0f) step_x = -1.05f;
    if (step_y >  1.0f) step_y =  1.0f;
    if (step_y < -1.0f) step_y = -1.0f;

    // P 控制器：根据像素误差计算物理位移并累加
    // 注意：这里的 += 和 -= 取决于你的摄像头安装方向。如果调换后发现机械臂反向跑，把加减号换一下即可。
    current_x_cm += step_x;
    current_y_cm -= step_y; 

    // 重新计算逆解并立刻更新 (视觉伺服需要极高实时性，这里跳过平滑函数直接驱动)
    kinematics_move(current_x_cm, current_y_cm, current_z_cm);
    
    // 更新全局角度状态并输出 PWM
    now_angle_1 = target_angle_1;
    now_angle_2 = target_angle_2;
    now_angle_3 = target_angle_3;
    now_angle_4 = target_angle_4;
    pwm_out_1(now_angle_1, now_angle_2, now_angle_3, now_angle_4, now_angle_5, now_angle_6);
    
    return 0; // 仍在对准中
}

/**
  * @brief  抓取逻辑：当视觉对准完成后调用，进行垂直下压和抓取
  */
void catch_box_1(void)
{
    // 0. 确保开始前爪子处于张开状态
    now_angle_6 = -65;
    pwm_out_1(now_angle_1, now_angle_2, now_angle_3, now_angle_4, now_angle_5, now_angle_6);
    HAL_Delay(2000);
		current_x_cm+=2.0;
		current_y_cm+=5.5;
		kinematics_move(current_x_cm, current_y_cm,current_z_cm); 
		current_z_cm=7.5;
    // 1. 直线下探抓取 (利用当前对准好的 current_x 和 current_y)
    kinematics_move(current_x_cm, current_y_cm,current_z_cm); 
    smooth_servo_control(target_angle_1, target_angle_2, target_angle_3, target_angle_4);
    HAL_Delay(2000);

    // 2. 闭合爪子
    now_angle_6 = -10;
    pwm_out_1(now_angle_1, now_angle_2, now_angle_3, now_angle_4, now_angle_5, now_angle_6);
    HAL_Delay(2000);

    // 3. 抓着物块抬起 (Z轴回到原来的巡航高度)
    kinematics_move(0, 25.0, 11.0); 
    smooth_servo_control_1(target_angle_1, target_angle_2, target_angle_3, target_angle_4);
    HAL_Delay(2000);
		smooth_servo_control_1(170, 0, 90, 45); 
    HAL_Delay(500);
    
    HAL_Delay(500);
		now_angle_6 = -90;
		pwm_out_1(now_angle_1, now_angle_2, now_angle_3, now_angle_4, now_angle_5, now_angle_6); 
		HAL_Delay(1000);
		servo_reset_begin_1();
}

/**
  * @brief  抓取 并 搬运 蓝色物体 (示例任务)
  */
void task_blue_1(void)
{
    catch_box_1();
    
    // 使用平滑控制移向收纳筐上方 (固定姿态)
    smooth_servo_control_1(170, 45, 45, 0); 
    HAL_Delay(500);
    
    smooth_servo_control_1(170, 45, 45, 45); 
    HAL_Delay(500);
    
    // 张开爪子放下物块
    now_angle_6 = -90;
    pwm_out_1(now_angle_1, now_angle_2, now_angle_3, now_angle_4, now_angle_5, now_angle_6); 
    HAL_Delay(1000);
    
    // 任务结束后，归位准备下一次识别
    servo_reset_begin_1();
}

/**
  * @brief  抓取 并 搬运 绿色物体 (示例任务)
  */
void task_green_1(void)
{
    catch_box_1();
    
    // 使用平滑控制移向收纳筐上方
    smooth_servo_control_1(150, 45, 45, 0); 
    HAL_Delay(500);
    
    // 张开爪子放下物块
    now_angle_6 = -90;
    pwm_out_1(now_angle_1, now_angle_2, now_angle_3, now_angle_4, now_angle_5, now_angle_6); 
    HAL_Delay(1000);
    
    // 任务结束后，归位准备下一次识别
    servo_reset_begin_1();
}









///**
//  * @brief  根据目标位置，计算机械臂的各个关节角度 (解析法优化版)
//  * @param  target_x 目标点的 x 坐标 (cm)



//  * @param  target_y 目标点的 y 坐标 (cm)
//  * @param  target_z 目标点的 z 坐标 (cm)
//  * @retval 无，结果将直接输出到全局变量 target_angle_1 ~ 4
//  */

//void servo_angle_calculate_1(float target_x, float target_y, float target_z)
//{
//    // 限制 Y 轴范围，防止机械臂超出工作空间
//    if (target_y >= 20.0f) target_y = 20.0f;
//    else if (target_y <= 3.0f) target_y = 3.0f;

//    // STM32 硬件参数 (单位: cm)
//    float bottom_r = 0.50f;   // 底部圆盘偏置
//    float len_0 = 11.00f;     // 底部高度
//    float len_1 = 10.50f;     // 第一段臂长
//    float len_2 = 14.50f;     // 第二段臂长
//    float len_3 = 15.00f;     // 末端臂长

//    float best_j1 = 90.0f, best_j2 = 90.0f, best_j3 = 0.0f, best_j4 = 0.0f;
//    int flag = 0;
//    int best_alpha = 0;

//    // 计算底部旋转角度 j1
//    if (target_x == 0) {
//        best_j1 = 90.0f;
//    } else {
//        best_j1 = 90.0f - atan(target_x / (target_y + bottom_r)) * 180.0f / pi;
//    }

//    // 预处理 y 轴偏移
//    float y_len = sqrt((target_y + bottom_r) * (target_y + bottom_r) + target_x * target_x);
//    float z_len = target_z;

//    // 寻找最佳夹角 Alpha (从 0度 到 -136度 试探，寻找最大的俯角)
//    for (int alpha = 0; alpha >= -136; alpha--)
//    {
//        float Alpha_rad = alpha * pi / 180.0f;
//        
//        float y_p = y_len - len_3 * cos(Alpha_rad);
//        float z_p = z_len - len_0 - len_3 * sin(Alpha_rad);

//        if (z_p < -len_0) continue; 
//        if (sqrt(y_p * y_p + z_p * z_p) > (len_1 + len_2)) continue;

//        float inner_acos1 = y_p / sqrt(y_p * y_p + z_p * z_p);
//        float ccc = acos(inner_acos1);
//        
//        float bbb = (y_p * y_p + z_p * z_p + len_1 * len_1 - len_2 * len_2) / (2.0f * len_1 * sqrt(y_p * y_p + z_p * z_p));
//        if (bbb > 1.0f || bbb < -1.0f) continue;

//        float zf_flag = (z_p < 0.0f) ? -1.0f : 1.0f;

//        float theta_j2 = ccc * zf_flag + acos(bbb);
//        theta_j2 = theta_j2 * 180.0f / pi;
//        if (theta_j2 > 180.0f || theta_j2 < 0.0f) continue;

//        float aaa = -(y_p * y_p + z_p * z_p - len_1 * len_1 - len_2 * len_2) / (2.0f * len_1 * len_2);
//        if (aaa > 1.0f || aaa < -1.0f) continue;

//        float theta_j3 = acos(aaa);
//        theta_j3 = 180.0f - theta_j3 * 180.0f / pi;
//        if (theta_j3 > 135.0f || theta_j3 < -135.0f) continue;

//        float theta_j4 = alpha - theta_j2 + theta_j3;
//        if (theta_j4 > 90.0f || theta_j4 < -90.0f) continue; 

//        // 记录最佳参数
//        if (alpha <= best_alpha) 
//        {
//            best_alpha = alpha;
//            best_j2 = theta_j2;
//            best_j3 = theta_j3;
//            best_j4 = theta_j4;
//            flag = 1;
//        }
//    }

//    if (flag) 
//    {
//        target_angle_1 = best_j1;
//        target_angle_2 = best_j2;
//        target_angle_3 = best_j3;
//        target_angle_4 = best_j4;
//    }
//}

///**
//  * @brief  开启PWM输出
//  */
//void robot_arm_init_1(void)
//{
//    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
//    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
//    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
//    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);
//    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
//    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
//}

///**
//  * @brief  将角度转换为对应的脉冲
//  */
//void angle_to_pulse_1(double angle_1, double angle_2, double angle_3, double angle_4, double angle_5, double angle_6)
//{
//    pulse_1 = (angle_1 + 10) * 2000 / 180 + 500; // 0~180°
//    pulse_2 = (-angle_2 + 90) * 2000 / 180 + 500;// -90~90°
//    pulse_3 = (angle_3 + 90) * 2000 / 180 + 500; // -90~90°
//    pulse_4 = (angle_4 + 90) * 2000 / 180 + 500; // -90~90°
//    pulse_5 = (angle_5 + 90) * 2000 / 180 + 500; // -90~90°
//    pulse_6 = (angle_6 + 90) * 2000 / 180 + 500; // -90~90°
//}

///**
//  * @brief  底层PWM输出 (修复 NULL 判断 Bug)
//  */
//void pwm_out_1(double angle_1, double angle_2, double angle_3, double angle_4, double angle_5, double angle_6)
//{
//    angle_to_pulse(angle_1, angle_2, angle_3, angle_4, angle_5, angle_6);
//    
//    // 确保脉冲在合理范围 (500~2500)
//    if (pulse_1 >= 500 && pulse_1 <= 2500)
//        __HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_1, (uint32_t)pulse_1);
//        
//    if (pulse_2 >= 500 && pulse_2 <= 2500)
//        __HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_2, (uint32_t)pulse_2);
//        
//    if (pulse_3 >= 500 && pulse_3 <= 2500)
//        __HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_3, (uint32_t)pulse_3);
//        
//    if (pulse_4 >= 500 && pulse_4 <= 2500)
//        __HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_4, (uint32_t)pulse_4);
//        
//    if (pulse_5 >= 500 && pulse_5 <= 2500)
//        __HAL_TIM_SetCompare(&htim3, TIM_CHANNEL_1, (uint32_t)pulse_5);
//        
//    if (pulse_6 >= 500 && pulse_6 <= 2500)
//        __HAL_TIM_SetCompare(&htim3, TIM_CHANNEL_2, (uint32_t)pulse_6);
//}

///**
//  * @brief  系统复位
//  */
//void servo_reset_begin_1(void)
//{
//    now_angle_1 = 90;
//    now_angle_2 = 0;
//    now_angle_3 = 0;
//    now_angle_4 = 0;
//    now_angle_5 = 0;
//    now_angle_6 = -90; // 复位时爪子张开
//    
//    smooth_servo_control(90, 45, 45, 0); 
//}

///**
//  * @brief  让舵机平稳移动 (修复“失忆” Bug)
//  */
//void smooth_servo_control_1(double target_angle_1, double target_angle_2, double target_angle_3, double target_angle_4) 
//{
//    double current_angles[4] = {now_angle_1, now_angle_2, now_angle_3, now_angle_4};
//    double angle_increment = 1.0; 
//    uint8_t all_reached = 0; 

//    while (all_reached == 0)
//    {
//        all_reached = 1; 

//        for (int i = 0; i < 4; i++)
//        {
//            double target_angle = 0;
//            switch (i) 
//            {
//                case 0: target_angle = target_angle_1; break;
//                case 1: target_angle = target_angle_2; break;
//                case 2: target_angle = target_angle_3; break;
//                case 3: target_angle = target_angle_4; break;
//            }

//            double error = target_angle - current_angles[i];
//            if (fabs(error) > angle_increment)
//            {
//                current_angles[i] += (error > 0) ? angle_increment : -angle_increment;
//                all_reached = 0; 
//            }
//            else 
//            {
//                current_angles[i] = target_angle;
//            }
//        }
//        
//        // 移动过程中，保持第5/6个舵机（爪子）的状态不变
//        pwm_out(current_angles[0], current_angles[1], current_angles[2], current_angles[3], now_angle_5, now_angle_6);
//        HAL_Delay(20); 
//    }
//    
//    // 动作执行完毕，更新全局状态 (非常关键！)
//    now_angle_1 = current_angles[0];
//    now_angle_2 = current_angles[1];
//    now_angle_3 = current_angles[2];
//    now_angle_4 = current_angles[3];
//}

///**
//  * @brief  抓取逻辑：移动到正上方 -> 下压 -> 闭合 -> 抬起
//  */
//void catch_box_1(void)
//{
//    coordinate_transformation(center_x, center_y);
//    
//    // Y轴机械误差补偿
//    if ((center_y_cm <= 8) || (center_y_cm >= 16) || (center_x_cm <= -3.0))
//    {
//        center_y_cm += 3.5;
//    }
//    else
//    {
//        center_y_cm += 3.0;
//    }

//    // 0. 确保开始前爪子处于张开状态 (-90度)
//    now_angle_6 = -90;
//    pwm_out(now_angle_1, now_angle_2, now_angle_3, now_angle_4, now_angle_5, now_angle_6);
//    HAL_Delay(500);

//    // 1. 移动到物块上方 (Z轴 5.0 cm)
//    servo_angle_calculate_1(center_x_cm, center_y_cm, 5.0); 
//    smooth_servo_control_1(target_angle_1, target_angle_2, target_angle_3, target_angle_4);
//    HAL_Delay(300);

//    // 2. 下探抓取 (Z轴 -4.5 cm，如撞击底板可调为 -4.0 或 -3.0)
//    servo_angle_calculate_1(center_x_cm, center_y_cm, -4.5); 
//    smooth_servo_control_1(target_angle_1, target_angle_2, target_angle_3, target_angle_4);
//    HAL_Delay(300);

//    // 3. 闭合爪子 (-10度)
//    now_angle_6 = -10;
//    pwm_out(now_angle_1, now_angle_2, now_angle_3, now_angle_4, now_angle_5, now_angle_6);
//    HAL_Delay(1000); // 给爪子留够闭合时间

//    // 4. 抓着物块抬起 (Z轴回到 5.0 cm)
//    servo_angle_calculate_1(center_x_cm, center_y_cm, 5.0); 
//    smooth_servo_control_1(target_angle_1, target_angle_2, target_angle_3, target_angle_4);
//    HAL_Delay(500);
//}

///**
//  * @brief  抓取 并 搬运 蓝色物体
//  */
//void task_blue_1(void)
//{
//    catch_box_1();
//    
//    // 使用平滑控制移向收纳筐上方
//    smooth_servo_control_1(170, 45, 45, 0); 
//    HAL_Delay(500);
//    
//    smooth_servo_control_1(170, 45, 45, 45); 
//    HAL_Delay(500);
//    
//    // 张开爪子放下物块
//    now_angle_6 = -90;
//    pwm_out(now_angle_1, now_angle_2, now_angle_3, now_angle_4, now_angle_5, now_angle_6); 
//    HAL_Delay(1000);
//}

///**
//  * @brief  抓取 并 搬运 绿色物体
//  */
//void task_green_1(void)
//{
//    catch_box_1();
//    
//    // 使用平滑控制移向收纳筐上方
//    smooth_servo_control_1(150, 45, 45, 0); 
//    HAL_Delay(500);
//    
//    // 张开爪子放下物块
//    now_angle_6 = -90;
//    pwm_out(now_angle_1, now_angle_2, now_angle_3, now_angle_4, now_angle_5, now_angle_6); 
//    HAL_Delay(1000);
//}
