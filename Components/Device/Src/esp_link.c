#include "esp_link.h"
#include <string.h>
#include "cmsis_os.h"
#include "usart.h"
#include "fdcan.h"
#include "Cubemars_Motor.h"
#include "INS_Task.h"
#include "INA228.h"

volatile uint8_t esp_robot_state    = ROBOT_STATE_RUNNING;
volatile bool    esp_stop_requested = false;
volatile uint8_t esp_last_command   = 0;
volatile uint8_t esp_cmd_count      = 0;
volatile uint8_t esp_link_period_ms = ESP_LINK_DEFAULT_PERIOD_MS;

static bool expect_period = false;   // last byte was CMD_SET_PERIOD, next one is the value

// DMA can't reach DTCM, so the TX buffer goes in AXI SRAM
__attribute__((section(".AXI_SRAM"))) static Robot_Telemetry_t telemetry;
static uint8_t rx_byte;

void ESP_Link_SetState(Robot_State_t state)
{
    esp_robot_state    = state;
    esp_stop_requested = (state == ROBOT_STATE_STOPPED || state == ROBOT_STATE_MAINTENANCE);
}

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

    // always sent: this is the feedback the ESP32 forwards to MQTT
    telemetry.state     = esp_robot_state;
    telemetry.cmd_count = esp_cmd_count;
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
        osDelayUntil(&wake, esp_link_period_ms);         // 10 ms = 100 Hz, set by the ESP32
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart10) return;

    bool valid = true;
    if (expect_period) {                 // second byte of CMD_SET_PERIOD
        expect_period = false;
        if (rx_byte >= ESP_LINK_MIN_PERIOD_MS && rx_byte <= ESP_LINK_MAX_PERIOD_MS) {
            esp_link_period_ms = rx_byte;
            esp_last_command = CMD_SET_PERIOD;
            esp_cmd_count++;
        }
        HAL_UART_Receive_IT(&huart10, &rx_byte, 1);
        return;
    }

    switch (rx_byte) {
    case CMD_SET_PERIOD:  expect_period = true; valid = false;          break;   // acked after the value
    case CMD_STOP:        ESP_Link_SetState(ROBOT_STATE_STOPPED);     break;
    case CMD_RESUME:      ESP_Link_SetState(ROBOT_STATE_RUNNING);     break;
    case CMD_CHARGE:      ESP_Link_SetState(ROBOT_STATE_CHARGING);    break;
    case CMD_MAINTENANCE: ESP_Link_SetState(ROBOT_STATE_MAINTENANCE); break;
    default:              valid = false;                              break;   // noise: no ack
    }

    if (valid) {
        esp_last_command = rx_byte;
        esp_cmd_count++;
    }

    HAL_UART_Receive_IT(&huart10, &rx_byte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart10)
        HAL_UART_Receive_IT(&huart10, &rx_byte, 1);
}