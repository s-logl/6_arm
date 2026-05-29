#include <math.h>
#include "servo.h"
// 宏定义常量
#define PI_F        3.14159265f
#define DEG2RAD_F   (PI_F / 180.0f)
#define RAD2DEG_F   (180.0f / PI_F)
#define PWM_RATIO   (2000.0f / 270.0f) // 270度舵机映射系数

// ================= 全局变量引入 =================
// 确保编译器知道这些变量在外部（或者在文件的上方）已经定义


// 状态码枚举
typedef enum {
    IK_SUCCESS = 0,
    IK_ERR_Z_BELOW_BASE = 1,
    IK_ERR_OUT_OF_REACH = 2,
    IK_ERR_JOINT2_LIMIT = 3,
    IK_ERR_JOINT2_ANGLE_LIMIT = 4,
    IK_ERR_JOINT1_LIMIT = 5,
    IK_ERR_JOINT1_ANGLE_LIMIT = 6,
    IK_ERR_JOINT3_ANGLE_LIMIT = 7
} IK_Status_e;

/**
 * @brief 机械臂逆运动学 (全局变量直出版)
 * @param x 目标点 X 坐标 (单位：cm)
 * @param y 目标点 Y 坐标 (单位：cm)
 * @param z 目标点 Z 坐标 (单位：cm)
 * @param Alpha 末端执行器俯仰角 (单位：度)
 * @return 状态码 (0 为成功，非 0 为错误)
 */
int kinematics_analysis_optimized(float x, float y, float z,float Alpha) {
    
    // ====== 严格匹配方程 l0, l1, l2, l3 的参数 ======
    const float bottom_r = 0.00f;  // 【修正】强制设为0，因 FK 方程中无此物理偏置
    const float len_1    = 11.00f; // L0=11cm
    const float len_2    = 10.50f; //  L1=10.5cm
    const float len_3    = 14.50f; //  L2=14.5cm
    const float len_4    = 15.00f; // L3=15cm
    // ========================================================
    
    
    // 1. 计算基座旋转角 (Base Yaw) -> 对应 theta_1
    float theta6;
    if(x == 0.0f && y == 0.0f) {
        theta6 = 0.0f;
    } else {
        // 【修正】必须是 atan2f(y, x)，匹配 x=cos(t1), y=sin(t1)
        theta6 = atan2f(y, x) * RAD2DEG_F; 
    }
		if (theta6 < 0.0f || theta6 > 180.0f) {
        // 如果 y 输入为负数，theta6 会算出负值；或者极端浮点误差导致 > 180
        return IK_ERR_JOINT1_ANGLE_LIMIT; 
    }
    
    // 2. 降维到 2D 平面
    float r = sqrtf(x*x + y*y) - bottom_r; 
    
    float alpha_rad = Alpha * DEG2RAD_F;
    float r_wrist = r - len_4 * cosf(alpha_rad);         
    float z_wrist = z - len_1 - len_4 * sinf(alpha_rad); 
    
    if(z_wrist < -len_1) return IK_ERR_Z_BELOW_BASE; 
    
    // 3. 求解三角形
    float d_square = r_wrist * r_wrist + z_wrist * z_wrist;
    float d = sqrtf(d_square);
    
    if(d > (len_2 + len_3)) return IK_ERR_OUT_OF_REACH; 
    
    // 4. 计算大臂相对水平面的仰角 theta5
    float angle_to_target = atan2f(z_wrist, r_wrist); 
    float cos_phi = (d_square + len_2*len_2 - len_3*len_3) / (2.0f * len_2 * d); 
    
    if(cos_phi > 1.0f || cos_phi < -1.0f) return IK_ERR_JOINT1_LIMIT; 
//		float theta5 = (angle_to_target - acosf(cos_phi)) * RAD2DEG_F;//肘部朝下
    float theta5 = (angle_to_target + acosf(cos_phi)) * RAD2DEG_F;
    if(theta5 > 180.0f || theta5 < 0.0f) return IK_ERR_JOINT1_ANGLE_LIMIT; 
    
    // 5. 计算小臂相对夹角 theta4 -> 对应 theta_3
    float cos_theta4_inner = (len_2*len_2 + len_3*len_3 - d_square) / (2.0f * len_2 * len_3);
    if (cos_theta4_inner > 1.0f || cos_theta4_inner < -1.0f) return IK_ERR_JOINT2_LIMIT; 
    
    float theta4 = 180.0f - acosf(cos_theta4_inner) * RAD2DEG_F;  
    if (theta4 > 90.0f || theta4 < -90.0f) return IK_ERR_JOINT2_ANGLE_LIMIT; 

    // 6. 全局赋值 (严格对应 theta_1, theta_2, theta_3, theta_4)
    target_angle_1 = (double)theta6;
    
    // 【验证确认】你的推断是对的！90度 - 仰角，完全符合 z = cos(t2) 的定义
    target_angle_2 = (double)(90.0f - theta5);

    target_angle_3 = (double)theta4;
    
    // 【修正】满足绝对角度(t2+t3+t4) = 90 - Alpha 的严格数学倒推
    target_angle_4 = (double)(theta5 - theta4 - Alpha); 
    
    return IK_SUCCESS; 
}




int kinematics_move(float x, float y, float z)
{
    // 保护：防止机械臂往后方打到自己或底座
    if (y < 0) return 0;

    int best_alpha = 1000; // 给一个不可能的初始值作为标志位
    int i;

    // ================= 智能姿态搜索 =================
    // 第一步：先测试最理想的抓取角度 -90度 (垂直向下)
    if (kinematics_analysis_optimized(x, y, z, -90.0f) == IK_SUCCESS) {
        best_alpha = -90;
    } 
    else {
        // 第二步：如果 -90 不行，从水平(0)向下搜索到(-135)
        for (i = 0; i >= -90; i--) {
            if (kinematics_analysis_optimized(x, y, z, (float)i) == IK_SUCCESS) {
                // 找到了一个可行的角度！
                best_alpha = i;
                
                // 找到即停止！避免出现过度卷曲的怪异姿态
                break; 
            }
        }
    }

    // ================= 执行动作 =================
    if (best_alpha != 1000)
    {
        // 找到了可行的 best_alpha，重新调用一次把结果刷入 target_angle 全局变量
        kinematics_analysis_optimized(x, y, z, (float)best_alpha);
        
        // 调用底层电机平滑控制函数 (已去掉 time 参数)
        // 底层函数应当内部维护 now_angle 向 target_angle 的缓慢插值步进
        smooth_servo_control(target_angle_1, target_angle_2, target_angle_3, target_angle_4);
        
        return 1; // 动作下发成功
    }
    
    return 0; // 整个空间都不存在能碰到该点的姿态 (目标太远)
}
