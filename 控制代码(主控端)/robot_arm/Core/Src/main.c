/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "oled.h"
#include "servo.h"
#include "openmv.h"
#include "servoc.h"


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint8_t usart1_rxbuff;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
	OLED_Init();
	OLED_Clear();
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
	
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
	HAL_UART_Receive_IT(&huart1,(void *)&usart1_rxbuff,1);
	
	robot_arm_init();	// ����pwm
	
	servo_reset_begin_1(); // ��λ
	//uint8_t start_cmd = 'S'; // 假设 'S' 是开始指令
	//HAL_UART_Transmit(&huart1, &start_cmd, 1, 100);
	
  /*
  //�����ڲ���
	char tx = 'A';
	HAL_UART_Transmit(&huart3,(uint8_t*)&tx,1,0xFFFF);

  OLED_ShowChar(20,20,'A',OLED_8X16);
  OLED_Update();
  */
	kinematics_move(current_x_cm, current_y_cm, current_z_cm);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		
    /* USER CODE END WHILE */
		
    /* USER CODE BEGIN 3 */
		
//			current_y_cm+=1.0;
//			kinematics_move(current_x_cm, current_y_cm, current_z_cm);
//			HAL_Delay(2000); 
		
//		if (openmv_data_ready == 1) 
//      {
//            openmv_data_ready = 0; // 清除标志位，处理当前帧

//            // 只有当识别到红绿蓝(不为'A')时，才进行视觉伺服追踪
//            if (color_type == 'R' || color_type == 'G' || color_type == 'B') 
//            {
////								HAL_Delay(10000); 
////							servo_angle_calculate(0.0f, 15.1f, 8.9f);
////							now_angle_1 = target_angle_1;
////    now_angle_2 = target_angle_2;
////    now_angle_3 = target_angle_3;
////    now_angle_4 = target_angle_4;
////    pwm_out_1(now_angle_1, now_angle_2, now_angle_3, now_angle_4, now_angle_5, now_angle_6);
//							
//                // 1. 计算像素误差 (目标坐标 - 画面正中心坐标)
//                float error_x = (float)center_x - 160.0f;
//                float error_y = (float)center_y - 120.0f;

//                // 2. 调用眼随手 P控制器进行微调对准
//                uint8_t is_aligned = visual_servo_align_1(error_x, error_y);
//								static uint8_t confirm_cnt = 0;
//                // 3. 如果已经对准画面中心
//                if (is_aligned == 1) 
//                {
//                    
//                    confirm_cnt++;
//                    
//                    // 连续确认 10 次都在中心，防止误判
//                    if (confirm_cnt >= 10) 
//                    {
//                        confirm_cnt = 0;
//                        
//                        // 执行抓取与搬运逻辑
//                        if (color_type == 'B') {
//                            task_blue_1();
//                        } else if (color_type == 'G') {
//                            task_green_1();
//                        } else if (color_type == 'R') {
//                            // task_red_1(); 
//                        }
//                        
//                        // 【关键修复】：动作执行完后，可能产生了旧的视觉缓冲数据
//                        // 强制清空标志位，丢弃在搬运过程中收到的“幽灵帧”
//                       openmv_data_ready = 0; 
//                        
//                        // 稍微延时，等待机械臂彻底停稳，再开始下一轮识别
//                        HAL_Delay(200); 
//                    }
//                }
//                else 
//                {
//                    // 如果没对准，清空确认计数器
//                    confirm_cnt = 0; 
//                }
//            }
//        }
//					HAL_Delay(10000);
//					kinematics_move(0.0f, 25.1f, 1.0f );
//					HAL_Delay(10000);
//					kinematics_move(3.0f, 25.1f, 1.0f );




if (openmv_data_ready == 1) 
      {
          openmv_data_ready = 0; // 第一时间清除标志位，允许串口接收下一帧

          static uint8_t confirm_cnt = 0; // 连续对准确认计数器

          // 1. 检查是否识别到了目标颜色 (R:红, G:绿, B:蓝)
          if (color_type == 'R' || color_type == 'G' || color_type == 'B') 
          {
              // OpenMV 的 QVGA 分辨率是 320x240。正中心坐标应该是 (160, 120)
              // 计算像素误差 = 当前坐标 - 画面中心坐标
              float error_x = (float)center_x - 160.0f;
              float error_y = (float)center_y - 120.0f;

              // 2. 调用眼随手 P控制器进行微调对准
              uint8_t is_aligned = visual_servo_align_1(error_x, error_y);
              
              // 3. 状态机：判断是否对准
              if (is_aligned == 1) 
              {
                  confirm_cnt++; // 累加确认次数
                  
                  // 连续 10 帧 (约 200-300ms) 都在中心，防止是因为摄像头晃动造成的误判
                  if (confirm_cnt >= 10) 
                  {
                      confirm_cnt = 0; // 清零，为下一次做准备
                      
                      // ================== 执行抓取与搬运逻辑 ==================
                      if (color_type == 'B') {
												catch_box_1();
//                          task_blue_1();
                      } 
//                      else if (color_type == 'G') {
//                          task_green_1();
//                      } 
//                      else if (color_type == 'R') {
//                          // task_red_1(); // 等你写好 task_red_1 后取消注释
//                      }
                      
                      // ================== 动作收尾清理 ==================
                      // 【重要】机械臂在搬运过程中，摄像头会乱晃并拍下很多“幽灵数据”堆积在串口
                      // 所以要在搬运结束后，强制丢弃掉这段时间的缓存数据
                      openmv_data_ready = 0; 
                      
                      // 稍微延时，等待机械臂回到初始位置并彻底停稳，再开始下一轮识别
                      HAL_Delay(3000); 
                  }
              }
              else 
              {
                  // 只要有一帧没有对准中心（正在移动中），确认计数器就清零
                  confirm_cnt = 0; 
              }
          }
          else if (color_type == 'A')
          {
              // 'A' 是你在 Python 端定义的“没找到任何色块”的状态
              // 目标丢失，立刻清空确认计数器，防止机械臂乱动
              confirm_cnt = 0;
              
              // (可选) 你可以在这里加入“巡视”逻辑
              // 例如：如果长时间没看到目标，让 current_x_cm 左右摆动一下寻找目标
          }
      }
//now_angle_6 = -60;
//    pwm_out_1(now_angle_1, now_angle_2, now_angle_3, now_angle_4, now_angle_5, now_angle_6);
//    HAL_Delay(1000);
//		
////		current_y_cm+=2.0;
////		current_z_cm=5.0;
////    // 1. 直线下探抓取 (利用当前对准好的 current_x 和 current_y)
////    kinematics_move(current_x_cm, current_y_cm,current_z_cm); 
////    smooth_servo_control(target_angle_1, target_angle_2, target_angle_3, target_angle_4);
////    HAL_Delay(10000);

//    // 2. 闭合爪子
//    now_angle_6 = -10;
//    pwm_out_1(now_angle_1, now_angle_2, now_angle_3, now_angle_4, now_angle_5, now_angle_6);
//    HAL_Delay(1000);
		
}
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint16_t tempt;/*������ʱ������Ž��ܵ�����*/
    if(huart->Instance == USART1)
    {
        tempt = usart1_rxbuff;
        
        openmv_receive_data(tempt);       
    }
	HAL_UART_Receive_IT(&huart1,(void *)&usart1_rxbuff,1);/*�ٴο��������ж�*/
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
