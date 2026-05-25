#include "EasyRobot_Plot.h"
#include "stm32f4xx_hal.h"

static uint8_t plot_tx_buffer[8192];
static uint8_t pid_rx_buffer[256];

void ER_Plot_Init(void) {
    SEGGER_RTT_Init();
    
    SEGGER_RTT_ConfigUpBuffer(RTT_PLOT_CH, "PlotData", plot_tx_buffer, 
                              sizeof(plot_tx_buffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    
    SEGGER_RTT_ConfigDownBuffer(RTT_PID_CH, "PIDParams", pid_rx_buffer,
                                sizeof(pid_rx_buffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP);
}

void ER_Plot_Send(float v0, float v1, float v2, float v3, float v4, float v5) {
    ER_PlotFrame_t frame;
    
    frame.head = 0x5AA5;
    frame.tick = HAL_GetTick();
    frame.val[0] = v0;
    frame.val[1] = v1;
    frame.val[2] = v2;
    frame.val[3] = v3;
    frame.val[4] = v4;
    frame.val[5] = v5;
    
    uint8_t *ptr = (uint8_t *)&frame;
    uint8_t sum = 0;
    for (int i = 2; i < sizeof(ER_PlotFrame_t) - 1; i++) {
        sum += ptr[i];
    }
    frame.checksum = sum;

    SEGGER_RTT_Write(RTT_PLOT_CH, &frame, sizeof(ER_PlotFrame_t));
}

int ER_PID_Receive(ER_PIDParams_t* params) {
    unsigned num_bytes = SEGGER_RTT_Read(RTT_PID_CH, params, sizeof(ER_PIDParams_t));
    
    if (num_bytes > 0) {
        SEGGER_RTT_printf(0, "[RTT] Received %u bytes\r\n", num_bytes);
    }
    
    if (num_bytes == sizeof(ER_PIDParams_t)) {
        SEGGER_RTT_printf(0, "[RTT] Head: 0x%04X (expected 0x5BB5)\r\n", params->head);
        
        if (params->head == 0x5BB5) {
            uint8_t *ptr = (uint8_t *)params;
            uint8_t sum = 0;
            for (int i = 2; i < sizeof(ER_PIDParams_t) - 1; i++) {
                sum += ptr[i];
            }
            
            SEGGER_RTT_printf(0, "[RTT] Checksum: calc=%u, recv=%u\r\n", sum, params->checksum);
            
            if (sum == params->checksum) {
                SEGGER_RTT_printf(0, "[RTT] Valid PID packet: motor=%u, kp=%.2f, ki=%.2f, kd=%.2f\r\n",
                    params->motor_id, params->kp, params->ki, params->kd);
                return 1;
            } else {
                SEGGER_RTT_printf(0, "[RTT] Checksum mismatch!\r\n");
            }
        } else {
            SEGGER_RTT_printf(0, "[RTT] Invalid head!\r\n");
        }
    }
    return 0;
}
