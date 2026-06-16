/* data_collect.c */
#include "data_collect.h"
#include "i2c.h"
#include "tim.h"
#include <stdio.h>
#include <math.h>
#include "pid.h"
#include "encoder.h"
#include "motor.h"
#include "NanoEdgeAI.h"

#define IMU_ADDR_6A  (0x6A << 1)
#define IMU_ADDR_6B  (0x6B << 1)
#define IMU_WHO_AM_I_REG  0x0F
#define IMU_WHO_AM_I_VAL  0x70

#define DC_NEAI_CLASS_UNDERVOLTAGE  0
#define DC_NEAI_CLASS_NORMAL        1
#define DC_NEAI_CLASS_KNOCK         2
#define DC_NEAI_CLASS_INSTALL_LOOSE 3
#define DC_NEAI_CLASS_FRICTION      4
#define DC_MONITOR_KEEP_SAMPLES     (DC_SAMPLES / 2U)
#define DC_MONITOR_STEP_SAMPLES     (DC_SAMPLES - DC_MONITOR_KEEP_SAMPLES)
#define DC_FRIC_RECENT_SAMPLES      64U
#define DC_FRIC_ACTIVITY_UPDATE_MS  80U
#define DC_FRIC_GYRO_MEAN_ON        2.70f
#define DC_FRIC_ACC_STD_ON          0.024f

static float dc_buffer[DC_BUFFER_SIZE];
static volatile uint16_t dc_index = 0;
static volatile DC_State_t dc_state = DC_IDLE;
static uint32_t dc_last_sample = 0;
static uint16_t dc_err_count = 0;
static uint16_t dc_recover_count = 0;
static uint16_t dc_bad_count = 0;
static uint16_t dc_valid_count = 0;
static float dc_last_good[6] = {0};
static uint16_t dc_imu_addr = IMU_ADDR_6A;
static uint8_t dc_imu_online = 0;
static uint8_t dc_neai_initialized = 0;
static float dc_neai_input[DC_SAMPLES * DC_IMU_AXES];
static float dc_neai_probabilities[NEAI_NUMBER_OF_CLASSES];
static uint16_t dc_monitor_index = 0;
static uint32_t dc_monitor_last_sample = 0;
static uint32_t dc_fric_activity_last_update = 0;
static DC_MonitorResult_t dc_monitor_result;
static uint8_t dc_monitor_valid_flags[DC_SAMPLES];

static int dc_NEAIToAppClassId(int neai_id)
{
    switch (neai_id)
    {
    case DC_NEAI_CLASS_NORMAL:
        return DC_APP_CLASS_NORMAL;
    case DC_NEAI_CLASS_UNDERVOLTAGE:
        return DC_APP_CLASS_UNDERVOLTAGE;
    case DC_NEAI_CLASS_KNOCK:
        return DC_APP_CLASS_KNOCK;
    case DC_NEAI_CLASS_INSTALL_LOOSE:
        return DC_APP_CLASS_INSTALL_LOOSE;
    case DC_NEAI_CLASS_FRICTION:
        return DC_APP_CLASS_FRICTION;
    default:
        return -1;
    }
}

static const char *dc_AppClassNameCn(int id)
{
    switch (id)
    {
    case DC_APP_CLASS_NORMAL:
        return "\xD5\xFD\xB3\xA3";
    case DC_APP_CLASS_UNDERVOLTAGE:
        return "\xC7\xB7\xD1\xB9\xD2\xEC\xB3\xA3";
    case DC_APP_CLASS_KNOCK:
        return "\xC7\xC3\xBB\xF7\xD2\xEC\xB3\xA3";
    case DC_APP_CLASS_INSTALL_LOOSE:
        return "\xB0\xB2\xD7\xB0\xCB\xC9\xB6\xAF\xD2\xEC\xB3\xA3";
    case DC_APP_CLASS_FRICTION:
        return "\xC4\xA6\xB2\xC1\xD2\xEC\xB3\xA3";
    default:
        return "\xCE\xB4\xD6\xAA\xC0\xE0\xB1\xF0";
    }
}

static uint8_t dc_IsAppNormalClass(int id)
{
    return (id == DC_APP_CLASS_NORMAL);
}

uint8_t DataCollect_IsAppNormalClass(int id)
{
    return dc_IsAppNormalClass(id);
}

const char *DataCollect_GetAppClassNameShort(int id)
{
    switch (id)
    {
    case DC_APP_CLASS_NORMAL:
        return "OK";
    case DC_APP_CLASS_UNDERVOLTAGE:
        return "LOWV";
    case DC_APP_CLASS_KNOCK:
        return "KNOCK";
    case DC_APP_CLASS_INSTALL_LOOSE:
        return "LOOSE";
    case DC_APP_CLASS_FRICTION:
        return "FRIC";
    default:
        return "WAIT";
    }
}

static enum neai_state dc_EnsureNanoEdgeInitialized(void)
{
    enum neai_state neai_ret;

    if (dc_neai_initialized)
    {
        return NEAI_OK;
    }

    neai_ret = neai_classification_init();
    if (neai_ret == NEAI_OK)
    {
        dc_neai_initialized = 1;
    }

    return neai_ret;
}

static enum neai_state dc_ClassifyBuffer(int *app_class_id, float *probability)
{
    enum neai_state neai_ret;
    int id_class = -1;

    neai_ret = dc_EnsureNanoEdgeInitialized();
    if (neai_ret != NEAI_OK)
    {
        return neai_ret;
    }

    for (uint16_t sample_id = 0; sample_id < DC_SAMPLES; sample_id++)
    {
        for (uint8_t axis = 0; axis < DC_IMU_AXES; axis++)
        {
            dc_neai_input[sample_id * DC_IMU_AXES + axis] =
                dc_buffer[sample_id * DC_AXES + axis];
        }
    }

    neai_ret = neai_classification(dc_neai_input, dc_neai_probabilities, &id_class);
    if (neai_ret == NEAI_OK)
    {
        *app_class_id = dc_NEAIToAppClassId(id_class);
        if (id_class >= 0 && id_class < NEAI_NUMBER_OF_CLASSES)
        {
            *probability = dc_neai_probabilities[id_class];
        }
        else
        {
            *probability = 0.0f;
        }
    }

    return neai_ret;
}

static void dc_MonitorRecountQuality(void)
{
    uint16_t valid_count = 0;

    for (uint16_t i = 0; i < dc_monitor_index; i++)
    {
        if (dc_monitor_valid_flags[i])
        {
            valid_count++;
        }
    }

    dc_valid_count = valid_count;
}

static void dc_MonitorSlideWindow(void)
{
    for (uint16_t dst = 0; dst < DC_MONITOR_KEEP_SAMPLES; dst++)
    {
        uint16_t src = dst + DC_MONITOR_STEP_SAMPLES;

        for (uint8_t axis = 0; axis < DC_AXES; axis++)
        {
            dc_buffer[dst * DC_AXES + axis] =
                dc_buffer[src * DC_AXES + axis];
        }
        dc_monitor_valid_flags[dst] = dc_monitor_valid_flags[src];
    }

    dc_monitor_index = DC_MONITOR_KEEP_SAMPLES;
    dc_bad_count = 0;
    dc_err_count = 0;
    dc_recover_count = 0;
    dc_MonitorRecountQuality();
}

static void dc_UpdateRecentFrictionActivity(uint8_t force)
{
    float gyro_sum = 0.0f;
    float acc_sum = 0.0f;
    float acc_sq_sum = 0.0f;
    uint32_t now = HAL_GetTick();
    uint16_t end = dc_monitor_index;
    uint16_t start = (end > DC_FRIC_RECENT_SAMPLES) ?
                     (uint16_t)(end - DC_FRIC_RECENT_SAMPLES) : 0U;
    uint16_t count = (uint16_t)(end - start);

    if (!force && (now - dc_fric_activity_last_update) < DC_FRIC_ACTIVITY_UPDATE_MS)
    {
        return;
    }
    dc_fric_activity_last_update = now;

    if (count == 0U)
    {
        dc_monitor_result.friction_active = 0;
        dc_monitor_result.recent_gyro_mean = 0.0f;
        dc_monitor_result.recent_acc_std = 0.0f;
        return;
    }

    for (uint16_t i = start; i < end; i++)
    {
        const float *sample = &dc_buffer[i * DC_AXES];
        float gx = sample[3];
        float gy = sample[4];
        float gz = sample[5];
        float ax = sample[0];
        float ay = sample[1];
        float az = sample[2];
        float gyro_norm = sqrtf(gx * gx + gy * gy + gz * gz);
        float acc_norm = sqrtf(ax * ax + ay * ay + az * az);

        gyro_sum += gyro_norm;
        acc_sum += acc_norm;
        acc_sq_sum += acc_norm * acc_norm;
    }

    float gyro_mean = gyro_sum / (float)count;
    float acc_mean = acc_sum / (float)count;
    float acc_var = (acc_sq_sum / (float)count) - (acc_mean * acc_mean);
    float acc_std = (acc_var > 0.0f) ? sqrtf(acc_var) : 0.0f;

    dc_monitor_result.recent_gyro_mean = gyro_mean;
    dc_monitor_result.recent_acc_std = acc_std;
    dc_monitor_result.friction_active =
        (gyro_mean >= DC_FRIC_GYRO_MEAN_ON || acc_std >= DC_FRIC_ACC_STD_ON) ? 1U : 0U;
}

static void dc_RunNanoEdgeClassification(void)
{
    enum neai_state neai_ret;
    int id_class = -1;
    int app_class_id = -1;
    const char *class_name;

    if (!dc_neai_initialized)
    {
        neai_ret = dc_EnsureNanoEdgeInitialized();
        if (neai_ret != NEAI_OK)
        {
            printf("[\xCA\xB6\xB1\xF0] \xB3\xF5\xCA\xBC\xBB\xAF\xCA\xA7\xB0\xDC\xA3\xBA\xD7\xB4\xCC\xAC\xC2\xEB=%d\r\n\r\n", neai_ret);
            return;
        }
        printf("[\xCA\xB6\xB1\xF0] \xB3\xF5\xCA\xBC\xBB\xAF\xB3\xC9\xB9\xA6\xA3\xBA\xB2\xC9\xD1\xF9\xB5\xE3=%d \xD6\xE1\xCA\xFD=%d \xC0\xE0\xB1\xF0\xCA\xFD=%d\r\n\r\n",
               neai_get_input_signal_size(),
               neai_get_axis_number(),
               neai_get_number_of_classes());
    }

    for (uint16_t sample_id = 0; sample_id < DC_SAMPLES; sample_id++)
    {
        for (uint8_t axis = 0; axis < DC_IMU_AXES; axis++)
        {
            dc_neai_input[sample_id * DC_IMU_AXES + axis] =
                dc_buffer[sample_id * DC_AXES + axis];
        }
    }

    neai_ret = neai_classification(dc_neai_input, dc_neai_probabilities, &id_class);
    if (neai_ret != NEAI_OK)
    {
        printf("[\xCA\xB6\xB1\xF0] \xB7\xD6\xC0\xE0\xCA\xA7\xB0\xDC\xA3\xBA\xD7\xB4\xCC\xAC\xC2\xEB=%d\r\n\r\n", neai_ret);
        return;
    }

    class_name = neai_get_class_name(id_class);
    app_class_id = dc_NEAIToAppClassId(id_class);
    printf("[\xCA\xB6\xB1\xF0] \xBD\xE1\xB9\xFB\xA3\xBA\xC0\xE0\xB1\xF0\xB1\xE0\xBA\xC5=%d \xC0\xE0\xB1\xF0=%s \xD7\xB4\xCC\xAC=%s \xC0\xE0\xB1\xF0\xCA\xFD=%d \xC4\xA3\xD0\xCD\xB1\xE0\xBA\xC5=%d \xD4\xAD\xCA\xBC=%s\r\n\r\n",
           app_class_id,
           dc_AppClassNameCn(app_class_id),
           dc_IsAppNormalClass(app_class_id) ? "\xD5\xFD\xB3\xA3" : "\xD2\xEC\xB3\xA3",
           NEAI_NUMBER_OF_CLASSES,
           id_class,
           (class_name != NULL) ? class_name : "NULL");

    for (int class_id = 0; class_id < NEAI_NUMBER_OF_CLASSES; class_id++)
    {
        const char *raw_name = neai_get_class_name(class_id);
        int app_id = dc_NEAIToAppClassId(class_id);
        printf("[\xCA\xB6\xB1\xF0] \xB8\xC5\xC2\xCA\xA3\xBA\xC0\xE0\xB1\xF0\xB1\xE0\xBA\xC5=%d \xC0\xE0\xB1\xF0=%s \xB8\xC5\xC2\xCA=%.2f \xC4\xA3\xD0\xCD\xB1\xE0\xBA\xC5=%d \xD4\xAD\xCA\xBC=%s\r\n\r\n",
               app_id,
               dc_AppClassNameCn(app_id),
               dc_neai_probabilities[class_id],
               class_id,
               (raw_name != NULL) ? raw_name : "NULL");
    }
}

static uint8_t dc_IMUSamplePlausible(const float *v)
{
    float accel_norm2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];

    if (accel_norm2 < 0.25f || accel_norm2 > 4.0f)
    {
        return 0;
    }

    for (int i = 3; i < 6; i++)
    {
        if (v[i] < -20.0f || v[i] > 20.0f)
        {
            return 0;
        }
    }

    return 1;
}

static void dc_I2C1_RecoverBus(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    HAL_I2C_DeInit(&hi2c1);

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    GPIO_InitStruct.Pin = GPIO_PIN_15;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    GPIO_InitStruct.Pin = GPIO_PIN_7;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
    HAL_Delay(2);

    for (uint8_t i = 0; i < 9; i++)
    {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
        HAL_Delay(1);
    }

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(2);

    MX_I2C1_Init();
}

static void dc_PrintPinPullupTest(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    HAL_I2C_DeInit(&hi2c1);

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    GPIO_InitStruct.Pin = GPIO_PIN_15;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    GPIO_InitStruct.Pin = GPIO_PIN_7;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    HAL_Delay(2);
    printf("[IMU] pullup test SCL(PA15)=%d SDA(PB7)=%d\r\n",
           HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15),
           HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7));
}

/* 重新初始化 IMU */
static void dc_IMU_Init(void)
{
    uint8_t val;
    val = 0x44;
    HAL_I2C_Mem_Write(&hi2c1, dc_imu_addr, 0x12, I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
    HAL_Delay(5);
    val = 0x06;
    HAL_I2C_Mem_Write(&hi2c1, dc_imu_addr, 0x10, I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
    HAL_Delay(5);
    val = 0x06;
    HAL_I2C_Mem_Write(&hi2c1, dc_imu_addr, 0x11, I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
    HAL_Delay(20);
}

/* I2C 完整恢复 */
static void dc_FullRecover(void)
{
    dc_I2C1_RecoverBus();
    dc_recover_count++;
    dc_IMU_Init();
}

/* 读 6 轴，返回本帧是否为干净读取 */
static uint8_t dc_ReadIMU(float *out)
{
    uint8_t buf[12];
    int16_t raw;
    HAL_StatusTypeDef ret;
    uint8_t clean = 1;

    for (uint8_t retry = 0; retry < 3; retry++)
    {
        ret = HAL_I2C_Mem_Read(&hi2c1, dc_imu_addr, 0x22,
                               I2C_MEMADD_SIZE_8BIT, buf, 12, 50);
        if (ret == HAL_OK)
        {
            break;
        }

        clean = 0;
        if (retry == 1)
        {
            dc_FullRecover();
        }
        else
        {
            HAL_Delay(1);
        }
    }

    if (ret != HAL_OK)
    {
        for (int i = 0; i < 6; i++) out[i] = dc_last_good[i];
        dc_err_count++;
        return 0;
    }

    /* 陀螺仪 (0x22-0x27) */
    raw = (int16_t)((buf[1] << 8) | buf[0]);
    out[3] = raw * 8.75f / 1000.0f;
    raw = (int16_t)((buf[3] << 8) | buf[2]);
    out[4] = raw * 8.75f / 1000.0f;
    raw = (int16_t)((buf[5] << 8) | buf[4]);
    out[5] = raw * 8.75f / 1000.0f;

    /* 加速度 (0x28-0x2D) */
    raw = (int16_t)((buf[7] << 8) | buf[6]);
    out[0] = raw * 0.061f / 1000.0f;
    raw = (int16_t)((buf[9] << 8) | buf[8]);
    out[1] = raw * 0.061f / 1000.0f;
    raw = (int16_t)((buf[11] << 8) | buf[10]);
    out[2] = raw * 0.061f / 1000.0f;

    if (!dc_IMUSamplePlausible(out))
    {
        for (int i = 0; i < 6; i++) out[i] = dc_last_good[i];
        dc_bad_count++;
        return 0;
    }

    for (int i = 0; i < 6; i++) dc_last_good[i] = out[i];
    return clean;
}

void DataCollect_Start(void)
{
    /* 关键：暂停 TIM6 PID 中断，避免打断 I2C */
    HAL_TIM_Base_Stop_IT(&htim6);

    DataCollect_DiagnoseIMU();
    if (!dc_imu_online)
    {
        __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
        HAL_TIM_Base_Start_IT(&htim6);
        printf("[DC] IMU offline, skip collect.\r\n");
        return;
    }

    dc_IMU_Init();

    dc_index = 0;
    dc_err_count = 0;
    dc_recover_count = 0;
    dc_bad_count = 0;
    dc_valid_count = 0;
    dc_fric_activity_last_update = 0;
    for (int i = 0; i < 6; i++) dc_last_good[i] = 0;
    for (uint16_t i = 0; i < DC_SAMPLES; i++) dc_monitor_valid_flags[i] = 0;
    dc_state = DC_COLLECTING;
    dc_last_sample = HAL_GetTick();
    printf("[DC] Collecting %d samples...\r\n", DC_SAMPLES);
}

void DataCollect_Stop(void)
{
    if (dc_state != DC_COLLECTING) return;

    dc_state = DC_IDLE;
    Encoder_PrepareResume();
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
    HAL_TIM_Base_Start_IT(&htim6);
    printf("[DC] Stopped by B1.\r\n");
}

void DataCollect_Process(void)
{
    if (dc_state != DC_COLLECTING) return;
    if (HAL_GetTick() - dc_last_sample < DC_SAMPLE_INTERVAL) return;
    dc_last_sample = HAL_GetTick();

    float *sample = &dc_buffer[dc_index * DC_AXES];
    sample[DC_IMU_AXES] = (float)dc_ReadIMU(sample);
    if (sample[DC_IMU_AXES] > 0.5f)
    {
        dc_valid_count++;
    }
    dc_index++;

    if (dc_index >= DC_SAMPLES)
    {
        dc_state = DC_DONE;
        /* 同步编码器计数 + 跳过第一次更新 */
        Encoder_PrepareResume();
        /* 清掉停止期间累积的 TIM6 pending 中断标志 */
        __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
        /* 恢复 TIM6 PID 中断 */
        HAL_TIM_Base_Start_IT(&htim6);

        for (uint16_t i = 0; i < DC_BUFFER_SIZE; i++)
        {
            if (i > 0) printf(" ");
            printf("%.4f", dc_buffer[i]);
        }
        printf("\r\n");

        printf("[DC] Done. Errors=%d/%d Recover=%d Bad=%d Valid=%d/%d.\r\n\r\n",
               dc_err_count, DC_SAMPLES, dc_recover_count, dc_bad_count,
               dc_valid_count, DC_SAMPLES);
        dc_RunNanoEdgeClassification();
        dc_state = DC_IDLE;
    }
}

void DataCollect_MonitorInit(void)
{
    DataCollect_MonitorReset();

    if (dc_imu_online)
    {
        dc_IMU_Init();
        dc_EnsureNanoEdgeInitialized();
    }
}

void DataCollect_MonitorReset(void)
{
    dc_monitor_index = 0;
    dc_monitor_last_sample = HAL_GetTick();
    dc_err_count = 0;
    dc_recover_count = 0;
    dc_bad_count = 0;
    dc_valid_count = 0;
    for (int i = 0; i < 6; i++) dc_last_good[i] = 0;

    dc_monitor_result.app_class_id = DC_APP_CLASS_UNKNOWN;
    dc_monitor_result.ready = 0;
    dc_monitor_result.quality_ok = 0;
    dc_monitor_result.probability = 0.0f;
    dc_monitor_result.valid_count = 0;
    dc_monitor_result.bad_count = 0;
    dc_monitor_result.error_count = 0;
    dc_monitor_result.recover_count = 0;
    dc_monitor_result.window_index = 0;
    dc_monitor_result.update_tick = HAL_GetTick();
    dc_monitor_result.friction_active = 0;
    dc_monitor_result.recent_gyro_mean = 0.0f;
    dc_monitor_result.recent_acc_std = 0.0f;
}

void DataCollect_MonitorProcess(void)
{
    float *sample;
    int app_class_id = DC_APP_CLASS_UNKNOWN;
    float probability = 0.0f;

    if (!dc_imu_online || dc_state == DC_COLLECTING)
    {
        return;
    }

    if (HAL_GetTick() - dc_monitor_last_sample < DC_SAMPLE_INTERVAL)
    {
        return;
    }
    dc_monitor_last_sample = HAL_GetTick();

    sample = &dc_buffer[dc_monitor_index * DC_AXES];
    sample[DC_IMU_AXES] = (float)dc_ReadIMU(sample);
    dc_monitor_valid_flags[dc_monitor_index] = (sample[DC_IMU_AXES] > 0.5f) ? 1U : 0U;
    if (sample[DC_IMU_AXES] > 0.5f)
    {
        dc_valid_count++;
    }

    dc_monitor_index++;
    dc_UpdateRecentFrictionActivity(0);
    if (dc_monitor_index < DC_SAMPLES)
    {
        return;
    }

    dc_monitor_result.ready = 1;
    dc_monitor_result.valid_count = dc_valid_count;
    dc_monitor_result.bad_count = dc_bad_count;
    dc_monitor_result.error_count = dc_err_count;
    dc_monitor_result.recover_count = dc_recover_count;
    dc_monitor_result.update_tick = HAL_GetTick();
    dc_monitor_result.window_index++;
    dc_monitor_result.quality_ok =
        (dc_valid_count >= 215U && dc_bad_count <= 20U && dc_err_count <= 10U);

    if (dc_ClassifyBuffer(&app_class_id, &probability) == NEAI_OK)
    {
        dc_monitor_result.app_class_id = app_class_id;
        dc_monitor_result.probability = probability;
    }
    else
    {
        dc_monitor_result.app_class_id = DC_APP_CLASS_UNKNOWN;
        dc_monitor_result.probability = 0.0f;
    }

    printf("[AI] Win=%lu Class=%s Prob=%.1f Quality=%s Valid=%u/%u Bad=%u Err=%u Rec=%u FricNow=%u G=%.2f Astd=%.3f\r\n",
           (unsigned long)dc_monitor_result.window_index,
           DataCollect_GetAppClassNameShort(dc_monitor_result.app_class_id),
           dc_monitor_result.probability,
           dc_monitor_result.quality_ok ? "OK" : "BAD",
           dc_monitor_result.valid_count,
           DC_SAMPLES,
           dc_monitor_result.bad_count,
           dc_monitor_result.error_count,
           dc_monitor_result.recover_count,
           dc_monitor_result.friction_active,
           dc_monitor_result.recent_gyro_mean,
           dc_monitor_result.recent_acc_std);

    dc_MonitorSlideWindow();
    dc_UpdateRecentFrictionActivity(1);
}

const DC_MonitorResult_t *DataCollect_GetMonitorResult(void)
{
    return &dc_monitor_result;
}

DC_State_t DataCollect_GetState(void)
{
    return dc_state;
}

static void dc_PrintProbe(uint16_t addr)
{
    uint8_t who = 0;
    HAL_StatusTypeDef ready;
    HAL_StatusTypeDef read_ret;

    ready = HAL_I2C_IsDeviceReady(&hi2c1, addr, 2, 20);
    read_ret = HAL_I2C_Mem_Read(&hi2c1, addr, IMU_WHO_AM_I_REG,
                                I2C_MEMADD_SIZE_8BIT, &who, 1, 50);

    printf("[IMU] addr=0x%02X ready=%d who=0x%02X read=%d err=0x%08lX\r\n",
           (unsigned int)(addr >> 1), ready, who, read_ret,
           HAL_I2C_GetError(&hi2c1));

    if (read_ret == HAL_OK && who == IMU_WHO_AM_I_VAL)
    {
        dc_imu_addr = addr;
        dc_imu_online = 1;
    }
}

void DataCollect_DiagnoseIMU(void)
{
    dc_imu_online = 0;
    dc_PrintPinPullupTest();
    dc_I2C1_RecoverBus();
    printf("[IMU] af pins SCL(PA15)=%d SDA(PB7)=%d\r\n",
           HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15),
           HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7));
    printf("[IMU] I2C1 probe start (expect WHO_AM_I=0x70)\r\n");
    dc_PrintProbe(IMU_ADDR_6A);
    dc_PrintProbe(IMU_ADDR_6B);
    printf("[IMU] active addr=0x%02X online=%d\r\n",
           (unsigned int)(dc_imu_addr >> 1), dc_imu_online);
    if (dc_imu_online)
    {
        dc_IMU_Init();
    }
}

uint8_t DataCollect_IMUOnline(void)
{
    return dc_imu_online;
}
