#ifndef EASYROBOT_PLOT_H
#define EASYROBOT_PLOT_H

#include "SEGGER_RTT.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#pragma pack(push, 1)
typedef struct {
    uint16_t head;
    uint32_t tick;
    float val[6];
    uint8_t checksum;
} ER_PlotFrame_t;

typedef struct {
    uint16_t head;
    uint8_t motor_id;
    float kp;
    float ki;
    float kd;
    float output_max;
    float integral_max;
    uint8_t checksum;
} ER_PIDParams_t;
#pragma pack(pop)

#define RTT_PLOT_CH 1
#define RTT_PID_CH  2

void ER_Plot_Init(void);
void ER_Plot_Send(float v0, float v1, float v2, float v3, float v4, float v5);

int ER_PID_Receive(ER_PIDParams_t* params);

#ifdef __cplusplus
}
#endif

#endif
