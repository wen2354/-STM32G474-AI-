/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "motor.h"
#include "encoder.h"
#include "pid.h"
#include "ssd1306.h"
#include <string.h>
#include "buzzer.h"
#include "data_collect.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LSM6DSV16X_ADDR          (0x6A << 1)
#define LSM6DSV16X_WHO_AM_I_REG  0x0F
#define LSM6DSV16X_ID            0x70
#define LSM6DSV16X_CTRL1_XL      0x10
#define LSM6DSV16X_CTRL2_G       0x11
#define LSM6DSV16X_OUTX_L_G      0x22
#define LSM6DSV16X_OUTX_L_A      0x28
#define LSM6DSV16X_XL_ODR_120HZ   (0x06 << 0)
#define LSM6DSV16X_G_ODR_120HZ    (0x06 << 0)
#define IMU_DIAG_ONLY             0
#define RUN_TARGET_RPM            100.0f
#define OLED_REFRESH_MS           200U
#define SERIAL_PRINT_MS           1000U
#define ABNORMAL_BEEP_PERIOD_MS   300U
#define ABNORMAL_BEEP_MS          80U
#define KNOCK_ALARM_HOLD_MS       1000U
#define FRIC_ALARM_HOLD_MS        800U
#define LED_SLOW_BLINK_HALF_MS    500U
#define LED_FAST_BLINK_HALF_MS    120U
#define LED_ACTIVE_LOW            0U
#define LED_PIN_DIAG_MODE         0U
#define DC_AUTO_GROUP_INTERVAL_MS  1000U
#define B1_DOUBLE_CLICK_MS         0U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;

/* USER CODE BEGIN PV */
volatile uint8_t motor_running = 0;        /* 电机当前状态 */
volatile uint8_t collect_mode = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void App_UpdateOled(void);
static void App_HandleAbnormalAlarm(void);
static void App_UpdateAlarmLed(void);
static void App_SetAlarmLed(uint8_t red_on, uint8_t yellow_on, uint8_t green_on);
static uint8_t App_BlinkOn(uint32_t now, uint32_t half_period_ms);
static void App_LedSelfTest(void);
#if LED_PIN_DIAG_MODE
static void App_RunLedPinDiag(void);
#endif

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
HAL_StatusTypeDef LSM6DSV16X_WriteReg(uint8_t reg, uint8_t data)
{
    return HAL_I2C_Mem_Write(&hi2c1,
                             LSM6DSV16X_ADDR,
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             &data,
                             1,
                             1000);
}
HAL_StatusTypeDef LSM6DSV16X_ReadReg(uint8_t reg, uint8_t *data, uint16_t len)
{
    return HAL_I2C_Mem_Read(&hi2c1,
                            LSM6DSV16X_ADDR,
                            reg,
                            I2C_MEMADD_SIZE_8BIT,
                            data,
                            len,
                            1000);
}
void LSM6DSV16X_Init(void)
{
    /* CTRL3_C: BDU + IF_INC */
    LSM6DSV16X_WriteReg(0x12, 0x44);
    HAL_Delay(10);

    /* CTRL1_XL: 120Hz + 2g */
    LSM6DSV16X_WriteReg(0x10, 0x06);
    HAL_Delay(10);

    /* CTRL2_G: 120Hz + 250dps */
    LSM6DSV16X_WriteReg(0x11, 0x06);
    HAL_Delay(10);
}
void LSM6DSV16X_ReadRaw(int16_t *ax, int16_t *ay, int16_t *az,
                        int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buf[6];

    /* 加速度 */
    LSM6DSV16X_ReadReg(LSM6DSV16X_OUTX_L_A, buf, 6);
    *ax = (int16_t)((buf[1] << 8) | buf[0]);
    *ay = (int16_t)((buf[3] << 8) | buf[2]);
    *az = (int16_t)((buf[5] << 8) | buf[4]);

    /* 陀螺仪 */
    LSM6DSV16X_ReadReg(LSM6DSV16X_OUTX_L_G, buf, 6);
    *gx = (int16_t)((buf[1] << 8) | buf[0]);
    *gy = (int16_t)((buf[3] << 8) | buf[2]);
    *gz = (int16_t)((buf[5] << 8) | buf[4]);
}
void LSM6DSV16X_CheckWhoAmI(void)
{
    uint8_t who = 0;
    HAL_StatusTypeDef ret;
    ret = LSM6DSV16X_ReadReg(LSM6DSV16X_WHO_AM_I_REG, &who, 1);
    printf("WHO_AM_I=0x%02X, ret=%d, err=0x%08lX\r\n",
           who, ret, HAL_I2C_GetError(&hi2c1));
}
float Acc_LSB_to_g(int16_t raw)
{
    return raw * 0.061f / 1000.0f;
}

float Gyro_LSB_to_dps(int16_t raw)
{
    return raw * 8.75f / 1000.0f;
}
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

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM6_Init();
  MX_I2C3_Init();
  /* USER CODE BEGIN 2 */
  App_SetAlarmLed(0, 0, 0);
  HAL_Delay(200);
  printf("\r\n===== STM32G474RE Start =====\r\n");
  printf("SYSCLK = %lu Hz\r\n", HAL_RCC_GetSysClockFreq());
  LSM6DSV16X_CheckWhoAmI();
  LSM6DSV16X_Init();
  DataCollect_DiagnoseIMU();
  DataCollect_MonitorInit();
  Motor_Init();
  Encoder_Init();
  Motor_SetSpeed(0);
  uint32_t last_print = 0;
  uint32_t last_oled = 0;
  PID_SpeedInit(8.0f, 1.0f, 0.0f);
  HAL_TIM_Base_Start_IT(&htim6);
  Buzzer_Init();
  App_LedSelfTest();
  SSD1306_Init();
  SSD1306_Fill(Black);
  SSD1306_SetCursor(0, 0);
  SSD1306_WriteString("System Init OK", Font_7x10, White);
  SSD1306_UpdateScreen();
  Buzzer_StartupTone();   /* 开机提示音 */
#if LED_PIN_DIAG_MODE
  App_RunLedPinDiag();
#endif
  HAL_Delay(1000);
  /* ===== 模式选择 ===== */
  /* 改为 1 进入数据采集模式，改为 0 正常运行 */
  collect_mode = 0;
#if IMU_DIAG_ONLY
  collect_mode = 0;
#endif
  if (collect_mode)
  {
      PID_SetTarget(100.0f);   /* 采集时电机保持转动 */
      motor_running = 1;
      printf("===== DATA COLLECT MODE =====\r\n");
      printf("Press B1 to start auto collect; press B1 again to stop. Gap=%lu ms, samples=%d\r\n",
             (unsigned long)DC_AUTO_GROUP_INTERVAL_MS, DC_SAMPLES);
  }
  printf("Encoder test start\r\n");
  /* USER CODE END 2 */

  /* Initialize led */
  BSP_LED_Init(LED_GREEN);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  BspCOMInit.BaudRate   = 115200;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  static uint8_t button_inited = 0;
	  static uint8_t button_last = 0;
	  static uint8_t b1_click_pending = 0;
	  static uint8_t auto_collect_enabled = 0;
	  static uint32_t b1_first_click_tick = 0;
	  static uint32_t next_auto_collect_tick = 0;
	  static DC_State_t last_dc_state = DC_IDLE;
	  uint8_t button_now = BSP_PB_GetState(BUTTON_USER);
	  if (!button_inited)
	  {
	      button_last = button_now;
	      button_inited = 1;
	  }
	  /* 按键检测 */
	  if (button_now != button_last)
	  {
	      HAL_Delay(30);
	      button_now = BSP_PB_GetState(BUTTON_USER);
	      if (button_now != button_last)
	      {
	          button_last = button_now;
#if IMU_DIAG_ONLY
	          if (button_now == BUTTON_PRESSED)
	          {
	              Buzzer_Beep(30);
	              DataCollect_DiagnoseIMU();
	          }
#else
	          if (button_now != BUTTON_PRESSED)
	          {
	              continue;
	          }
	          if (b1_click_pending &&
	              (HAL_GetTick() - b1_first_click_tick) <= B1_DOUBLE_CLICK_MS)
	          {
	              /* 采集模式：每按一次采一个 buffer */
	              b1_click_pending = 0;
	              auto_collect_enabled = !auto_collect_enabled;
	              Buzzer_Beep(50);
	              if (auto_collect_enabled)
	              {
	                  next_auto_collect_tick = HAL_GetTick();
	                  printf("[DC] Auto collect START. Gap=%lu ms. Double click B1 to stop.\r\n",
	                         (unsigned long)DC_AUTO_GROUP_INTERVAL_MS);
	              }
	              else
	              {
	                  next_auto_collect_tick = 0;
	                  DataCollect_Stop();
	                  printf("[DC] Auto collect STOP.\r\n");
	              }
	          }
	          else
	          {
	              /* 正常模式：启停电机 */
	              b1_click_pending = 1;
	              b1_first_click_tick = HAL_GetTick();
	          }
#endif
	      }
	  }
	  /* 每 500ms 串口打印（采集时暂停） */
#if !IMU_DIAG_ONLY
	  if (b1_click_pending &&
	      (HAL_GetTick() - b1_first_click_tick) > B1_DOUBLE_CLICK_MS)
	  {
	      b1_click_pending = 0;
	      motor_running = !motor_running;
	      if (motor_running)
	      {
	          DataCollect_DiagnoseIMU();
	          DataCollect_MonitorInit();
	          PID_SetTarget(RUN_TARGET_RPM);
	          Buzzer_StartTone();
	          printf(">>> Motor RUN, target=%.0f RPM\r\n", RUN_TARGET_RPM);
	      }
	      else
	      {
	          PID_SetTarget(0.0f);
	          Motor_SetSpeed(0);
	          DataCollect_MonitorReset();
	          Buzzer_StopTone();
	          printf(">>> Motor STOP\r\n");
	      }
	  }
#endif
	  if (DataCollect_GetState() != DC_COLLECTING)
	  {
#if IMU_DIAG_ONLY
	      if (HAL_GetTick() - last_print >= 1000)
	      {
	          last_print = HAL_GetTick();
	          DataCollect_DiagnoseIMU();
	      }
#else
	      if (HAL_GetTick() - last_print >= SERIAL_PRINT_MS)
	      {
	          const DC_MonitorResult_t *ai = DataCollect_GetMonitorResult();
	          last_print = HAL_GetTick();
	          printf("Run=%d Tgt=%d RPM=%d PWM=%d AI=%s Prob=%.1f Valid=%u/%u Bad=%u Err=%u\r\n",
	                 motor_running,
	                 (int)PID_GetTarget(),
	                 (int)Encoder_GetRPM(),
	                 (int)PID_GetOutput(),
	                 DataCollect_GetAppClassNameShort(ai->app_class_id),
	                 ai->probability,
	                 ai->valid_count,
	                 DC_SAMPLES,
	                 ai->bad_count,
	                 ai->error_count);
	      }
#endif
	  }
	    /* 数据采集处理 */
	    DataCollect_Process();
	    if (motor_running)
	    {
	        DataCollect_MonitorProcess();
	    }
	    App_HandleAbnormalAlarm();
	    App_UpdateAlarmLed();
#if !IMU_DIAG_ONLY
	    DC_State_t dc_state = DataCollect_GetState();
	    uint32_t now = HAL_GetTick();
	    auto_collect_enabled = 0;

	        if (auto_collect_enabled && last_dc_state == DC_COLLECTING && dc_state == DC_IDLE)
	        {
	            next_auto_collect_tick = now + DC_AUTO_GROUP_INTERVAL_MS;
	        }

	        if (auto_collect_enabled && dc_state == DC_IDLE &&
	            (int32_t)(now - next_auto_collect_tick) >= 0)
	        {
	            DataCollect_Start();
	            dc_state = DataCollect_GetState();
	            if (dc_state == DC_IDLE)
	            {
	                next_auto_collect_tick = now + DC_AUTO_GROUP_INTERVAL_MS;
	            }
	        }

	        last_dc_state = dc_state;
#endif
	    /* 每 200ms 刷新 OLED */
	    if (HAL_GetTick() - last_oled >= OLED_REFRESH_MS)
	    {
	        last_oled = HAL_GetTick();
	        App_UpdateOled();
	    }
//	    if (HAL_GetTick() - last_oled >= 200)
//	    {
//	        last_oled = HAL_GetTick();
//	        char buf[24];
//
//	        SSD1306_Fill(Black);
//
//	        /* 标题：黄色区 (y=0~15) */
//	        SSD1306_SetCursor(0, 3);
//	        SSD1306_WriteString("Motor AI Monitor", Font_7x10, White);
//
//	        /* 数据行：全部进入蓝色区 (y>=16) */
//	        SSD1306_SetCursor(0, 18);
//	        sprintf(buf, "Target: %d RPM", (int)PID_GetTarget());
//	        SSD1306_WriteString(buf, Font_7x10, White);
//
//	        SSD1306_SetCursor(0, 30);
//	        sprintf(buf, "Speed : %d RPM", (int)Encoder_GetRPM());
//	        SSD1306_WriteString(buf, Font_7x10, White);
//
//	        SSD1306_SetCursor(0, 42);
//	        sprintf(buf, "PWM   : %d", (int)PID_GetOutput());
//	        SSD1306_WriteString(buf, Font_7x10, White);
//
//	        SSD1306_SetCursor(0, 54);
//	        SSD1306_WriteString(motor_running ? "Status: RUN" : "Status: STOP",
//	                            Font_7x10, White);
//
//	        SSD1306_UpdateScreen();
//	    }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        Encoder_Update();    /* 先更新转速 */
        PID_SpeedLoop();     /* 再做 PID 闭环 */
    }
}

static void App_UpdateOled(void)
{
    char buf[24];
    const DC_MonitorResult_t *ai = DataCollect_GetMonitorResult();

    SSD1306_Fill(Black);
    SSD1306_SetCursor(0, 0);
    SSD1306_WriteString("Motor AI Monitor", Font_7x10, White);

    SSD1306_SetCursor(0, 16);
    sprintf(buf, "%s AI:%s %.0f",
            motor_running ? "RUN " : "STOP",
            DataCollect_GetAppClassNameShort(ai->app_class_id),
            ai->probability);
    SSD1306_WriteString(buf, Font_7x10, White);

    SSD1306_SetCursor(0, 28);
    sprintf(buf, "T:%d R:%d",
            (int)PID_GetTarget(),
            (int)Encoder_GetRPM());
    SSD1306_WriteString(buf, Font_7x10, White);

    SSD1306_SetCursor(0, 40);
    sprintf(buf, "PWM:%d IMU:%s",
            (int)PID_GetOutput(),
            DataCollect_IMUOnline() ? "ON" : "OFF");
    SSD1306_WriteString(buf, Font_7x10, White);

    SSD1306_SetCursor(0, 52);
    if (!ai->ready)
    {
        SSD1306_WriteString("Q:WAIT", Font_7x10, White);
    }
    else
    {
        sprintf(buf, "Q:%s V:%u B:%u",
                ai->quality_ok ? "OK" : "BAD",
                ai->valid_count,
                ai->bad_count);
        SSD1306_WriteString(buf, Font_7x10, White);
    }

    SSD1306_UpdateScreen();
}

static void App_SetAlarmLed(uint8_t red_on, uint8_t yellow_on, uint8_t green_on)
{
    GPIO_PinState red_state = red_on ? GPIO_PIN_SET : GPIO_PIN_RESET;
    GPIO_PinState yellow_state = yellow_on ? GPIO_PIN_SET : GPIO_PIN_RESET;
    GPIO_PinState green_state = green_on ? GPIO_PIN_SET : GPIO_PIN_RESET;

#if LED_ACTIVE_LOW
    red_state = red_on ? GPIO_PIN_RESET : GPIO_PIN_SET;
    yellow_state = yellow_on ? GPIO_PIN_RESET : GPIO_PIN_SET;
    green_state = green_on ? GPIO_PIN_RESET : GPIO_PIN_SET;
#endif

    HAL_GPIO_WritePin(ALARM_LED_RED_GPIO_Port, ALARM_LED_RED_Pin,
                      red_state);
    HAL_GPIO_WritePin(ALARM_LED_YELLOW_GPIO_Port, ALARM_LED_YELLOW_Pin,
                      yellow_state);
    HAL_GPIO_WritePin(ALARM_LED_GREEN_GPIO_Port, ALARM_LED_GREEN_Pin,
                      green_state);
}

static uint8_t App_BlinkOn(uint32_t now, uint32_t half_period_ms)
{
    if (half_period_ms == 0U)
    {
        return 0;
    }
    return ((now / half_period_ms) & 1U) == 0U;
}

static void App_LedSelfTest(void)
{
    App_SetAlarmLed(1, 0, 0);
    HAL_Delay(600);
    App_SetAlarmLed(0, 1, 0);
    HAL_Delay(600);
    App_SetAlarmLed(0, 0, 1);
    HAL_Delay(600);
    App_SetAlarmLed(0, 0, 0);
}

#if LED_PIN_DIAG_MODE
static void App_RunLedPinDiag(void)
{
    while (1)
    {
        SSD1306_Fill(Black);
        SSD1306_SetCursor(0, 0);
        SSD1306_WriteString("LED PIN TEST", Font_7x10, White);

        SSD1306_SetCursor(0, 16);
        SSD1306_WriteString("PC1 HIGH", Font_7x10, White);
        SSD1306_UpdateScreen();
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_RESET);
        HAL_Delay(1000);

        SSD1306_SetCursor(0, 16);
        SSD1306_WriteString("PC1 LOW ", Font_7x10, White);
        SSD1306_UpdateScreen();
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_RESET);
        HAL_Delay(1000);

        SSD1306_SetCursor(0, 16);
        SSD1306_WriteString("PC2 HIGH", Font_7x10, White);
        SSD1306_UpdateScreen();
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_RESET);
        HAL_Delay(1000);

        SSD1306_SetCursor(0, 16);
        SSD1306_WriteString("PC2 LOW ", Font_7x10, White);
        SSD1306_UpdateScreen();
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_RESET);
        HAL_Delay(1000);

        SSD1306_SetCursor(0, 16);
        SSD1306_WriteString("PC3 HIGH", Font_7x10, White);
        SSD1306_UpdateScreen();
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_SET);
        HAL_Delay(1000);

        SSD1306_SetCursor(0, 16);
        SSD1306_WriteString("PC3 LOW ", Font_7x10, White);
        SSD1306_UpdateScreen();
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_RESET);
        HAL_Delay(1000);
    }
}
#endif

static void App_UpdateAlarmLed(void)
{
    static uint32_t knock_led_until = 0;
    static uint32_t fric_led_until = 0;
    static int last_class_id = DC_APP_CLASS_UNKNOWN;
    const DC_MonitorResult_t *ai = DataCollect_GetMonitorResult();
    uint32_t now = HAL_GetTick();
    uint8_t red_on = 0;
    uint8_t yellow_on = 0;
    uint8_t green_on = 0;

    if (!motor_running)
    {
        knock_led_until = 0;
        fric_led_until = 0;
        last_class_id = DC_APP_CLASS_UNKNOWN;
        App_SetAlarmLed(0, 0, 0);
        return;
    }

    if (!DataCollect_IMUOnline() || !ai->ready)
    {
        yellow_on = App_BlinkOn(now, LED_SLOW_BLINK_HALF_MS);
        fric_led_until = 0;
        last_class_id = DC_APP_CLASS_UNKNOWN;
        App_SetAlarmLed(0, yellow_on, 0);
        return;
    }

    switch (ai->app_class_id)
    {
    case DC_APP_CLASS_NORMAL:
        green_on = 1;
        knock_led_until = 0;
        fric_led_until = 0;
        break;

    case DC_APP_CLASS_UNDERVOLTAGE:
        yellow_on = App_BlinkOn(now, LED_SLOW_BLINK_HALF_MS);
        knock_led_until = 0;
        fric_led_until = 0;
        break;

    case DC_APP_CLASS_KNOCK:
        if (last_class_id != DC_APP_CLASS_KNOCK)
        {
            knock_led_until = now + KNOCK_ALARM_HOLD_MS;
        }
        red_on = ((int32_t)(now - knock_led_until) < 0) ?
                 App_BlinkOn(now, LED_FAST_BLINK_HALF_MS) : 0;
        fric_led_until = 0;
        break;

    case DC_APP_CLASS_INSTALL_LOOSE:
        red_on = App_BlinkOn(now, LED_SLOW_BLINK_HALF_MS);
        knock_led_until = 0;
        fric_led_until = 0;
        break;

    case DC_APP_CLASS_FRICTION:
        if (ai->friction_active)
        {
            fric_led_until = now + FRIC_ALARM_HOLD_MS;
        }
        red_on = ((int32_t)(now - fric_led_until) < 0) ? 1U : 0U;
        knock_led_until = 0;
        break;

    default:
        yellow_on = App_BlinkOn(now, LED_SLOW_BLINK_HALF_MS);
        knock_led_until = 0;
        fric_led_until = 0;
        break;
    }

    last_class_id = ai->app_class_id;
    App_SetAlarmLed(red_on, yellow_on, green_on);
}

static void App_HandleAbnormalAlarm(void)
{
    static uint32_t last_beep_tick = 0;
    static uint32_t knock_alarm_until = 0;
    static uint32_t fric_alarm_until = 0;
    static int last_class_id = DC_APP_CLASS_UNKNOWN;
    const DC_MonitorResult_t *ai = DataCollect_GetMonitorResult();
    uint32_t now = HAL_GetTick();
    uint8_t alarm_active = 0;

    if (!motor_running || !ai->ready)
    {
        last_class_id = DC_APP_CLASS_UNKNOWN;
        knock_alarm_until = 0;
        fric_alarm_until = 0;
        return;
    }

    if (DataCollect_IsAppNormalClass(ai->app_class_id))
    {
        last_class_id = ai->app_class_id;
        knock_alarm_until = 0;
        fric_alarm_until = 0;
        return;
    }

    if (ai->app_class_id == DC_APP_CLASS_KNOCK)
    {
        if (last_class_id != DC_APP_CLASS_KNOCK)
        {
            knock_alarm_until = now + KNOCK_ALARM_HOLD_MS;
        }
        alarm_active = ((int32_t)(now - knock_alarm_until) < 0);
        fric_alarm_until = 0;
    }
    else if (ai->app_class_id == DC_APP_CLASS_FRICTION)
    {
        if (ai->friction_active)
        {
            fric_alarm_until = now + FRIC_ALARM_HOLD_MS;
        }
        alarm_active = ((int32_t)(now - fric_alarm_until) < 0);
        knock_alarm_until = 0;
    }
    else
    {
        alarm_active = 1;
        knock_alarm_until = 0;
        fric_alarm_until = 0;
    }

    last_class_id = ai->app_class_id;

    if (alarm_active && now - last_beep_tick >= ABNORMAL_BEEP_PERIOD_MS)
    {
        Buzzer_Beep(ABNORMAL_BEEP_MS);
        last_beep_tick = HAL_GetTick();
    }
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
#ifdef USE_FULL_ASSERT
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
