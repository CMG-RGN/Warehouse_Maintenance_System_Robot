#include "esp_link.h"
#include <string.h>
#include "cmsis_os.h"
#include "usart.h"
#include "fdcan.h"
#include "Cubemars_Motor.h"
#include "INS_Task.h"
#include "INA228.h"

volatile bool    esp_stop_requested = false;
volatile uint8_t esp_last_command   = 0;

// DMA can't reach DTCM, so the TX buffer goes in AXI SRAM
__attribute__((section(".AXI_SRAM"))) static Robot_Telemetry_t telemetry;
static uint8_t rx_byte;

static void fill_telemetry(void)
{
    uint32_t now = HAL_GetTick();

    memset(&telemetry, 0, sizeof(telemetry));
    telemetry.header[0] = 0xAA;
    telemetry.header[1] = 0x55;
    telemetry.time_ms = now;

#if ESP_SEND_MOTORS
    for (int i = 0; i < 4; i++) {
        CM_Motor_Data_Typedef *m = &CM_Chassis_Motor[i].Data;
        telemetry.motor[i].velocity    = m->Velocity;
        telemetry.motor[i].position    = m->Position;
        telemetry.motor[i].torque      = m->Torque;
        telemetry.motor[i].temperature = m->Temperature;
        telemetry.motor[i].error       = m->Error;
        telemetry.motor[i].online      = (now - (uint32_t)m->LastTimestamp) < 100;
    }
#endif

#if ESP_SEND_POWER
    telemetry.voltage = INA228_ReadBusVoltage();
    telemetry.current = INA228_ReadCurrent();
    telemetry.power   = INA228_ReadPower();
#endif

#if ESP_SEND_IMU
    for (int i = 0; i < 3; i++) {
        telemetry.accel[i] = INS_Info.Accel[i];
        telemetry.gyro[i]  = INS_Info.Gyro[i];
        telemetry.angle[i] = INS_Info.Angle[i];
    }
#endif

#if ESP_SEND_CAN
    telemetry.can1_errors = hfdcan1.Instance->ECR & FDCAN_ECR_TEC;
    telemetry.can2_errors = hfdcan2.Instance->ECR & FDCAN_ECR_TEC;
#endif
}

void ESP_Link_Task(void const *argument)
{
#if ESP_SEND_POWER
    INA228_Init();
#endif
    HAL_UART_Receive_IT(&huart10, &rx_byte, 1);

    uint32_t wake = osKernelSysTick();
    for (;;) {
        if (huart10.gState == HAL_UART_STATE_READY) {   // previous frame finished
            fill_telemetry();
            HAL_UART_Transmit_DMA(&huart10, (uint8_t *)&telemetry, sizeof(telemetry));
        }
        osDelayUntil(&wake, 10);                         // 100 Hz
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart10) return;

    esp_last_command = rx_byte;
    if (rx_byte == CMD_STOP)   esp_stop_requested = true;
    if (rx_byte == CMD_RESUME) esp_stop_requested = false;

    HAL_UART_Receive_IT(&huart10, &rx_byte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart10)
        HAL_UART_Receive_IT(&huart10, &rx_byte, 1);
}