/* data_collect.h */
#ifndef DATA_COLLECT_H
#define DATA_COLLECT_H

#include "main.h"

#define DC_IMU_AXES         6
#define DC_AXES             7
#define DC_SAMPLES          256
#define DC_BUFFER_SIZE      (DC_SAMPLES * DC_AXES)
#define DC_SAMPLE_INTERVAL  10

#define DC_APP_CLASS_UNKNOWN       (-1)
#define DC_APP_CLASS_NORMAL         0
#define DC_APP_CLASS_UNDERVOLTAGE   1
#define DC_APP_CLASS_KNOCK          2
#define DC_APP_CLASS_INSTALL_LOOSE  3
#define DC_APP_CLASS_FRICTION       4

typedef struct {
    int app_class_id;
    uint8_t ready;
    uint8_t quality_ok;
    float probability;
    uint16_t valid_count;
    uint16_t bad_count;
    uint16_t error_count;
    uint16_t recover_count;
    uint32_t window_index;
    uint32_t update_tick;
    uint8_t friction_active;
    float recent_gyro_mean;
    float recent_acc_std;
} DC_MonitorResult_t;

typedef enum {
    DC_IDLE = 0,
    DC_COLLECTING,
    DC_DONE
} DC_State_t;

void DataCollect_Start(void);
void DataCollect_Stop(void);
void DataCollect_Process(void);
DC_State_t DataCollect_GetState(void);
void DataCollect_DiagnoseIMU(void);
uint8_t DataCollect_IMUOnline(void);
void DataCollect_MonitorInit(void);
void DataCollect_MonitorReset(void);
void DataCollect_MonitorProcess(void);
const DC_MonitorResult_t *DataCollect_GetMonitorResult(void);
uint8_t DataCollect_IsAppNormalClass(int id);
const char *DataCollect_GetAppClassNameShort(int id);

#endif
