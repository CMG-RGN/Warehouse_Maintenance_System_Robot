#ifndef ESP_LINK_H
#define ESP_LINK_H

#include <stdint.h>
#include <stdbool.h>

// 1 = send real values, 0 = send zeros
#define ESP_SEND_MOTORS  1
#define ESP_SEND_POWER   1   // INA228
#define ESP_SEND_IMU     1
#define ESP_SEND_CAN     1

typedef enum {
    ROBOT_STATE_RUNNING     = 0,
    ROBOT_STATE_STOPPED     = 1,
    ROBOT_STATE_CHARGING    = 2,
    ROBOT_STATE_MAINTENANCE = 3,
} Robot_State_t;

typedef struct __attribute__((packed)) {
    float   velocity;      // rad/s
    float   position;      // rad
    float   torque;        // N.m
    int8_t  temperature;   // °C
    int8_t  error;
    uint8_t online;
} Motor_Telemetry_t;

typedef struct __attribute__((packed)) {
    uint8_t header[2];     // 0xAA 0x55
    uint32_t time_ms;
    Motor_Telemetry_t motor[4];
    float voltage;         // V
    float current;         // A
    float power;           // W
    float accel[3];        // m/s^2
    float gyro[3];         // rad/s
    float angle[3];        // rad
    uint8_t can1_errors;
    uint8_t can2_errors;
    uint8_t state;         // Robot_State_t, the robot's actual state
    uint8_t cmd_count;     // +1 for every valid command received (acknowledgement)
} Robot_Telemetry_t;       // 118 bytes

_Static_assert(sizeof(Robot_Telemetry_t) == 118, "ESP32 robot_link.py FORMAT must match this size");

// Commands from the ESP32 are single bytes
#define CMD_STOP        'S'
#define CMD_RESUME      'R'
#define CMD_CHARGE      'C'
#define CMD_MAINTENANCE 'M'
#define CMD_SET_PERIOD  'P'   // followed by one byte: telemetry period in ms

#define ESP_LINK_DEFAULT_PERIOD_MS 12   // 83.3 Hz until the ESP32 asks for something else
#define ESP_LINK_MIN_PERIOD_MS      5
#define ESP_LINK_MAX_PERIOD_MS    100

extern volatile uint8_t esp_link_period_ms;

extern volatile uint8_t esp_robot_state;     // Robot_State_t; chassis/other tasks should follow it
extern volatile bool    esp_stop_requested;  // true while STOPPED or in MAINTENANCE
extern volatile uint8_t esp_last_command;
extern volatile uint8_t esp_cmd_count;

// Other tasks call this when the state changes on its own (e.g. charging finished -> RUNNING)
void ESP_Link_SetState(Robot_State_t state);

void ESP_Link_Task(void const *argument);

#endif