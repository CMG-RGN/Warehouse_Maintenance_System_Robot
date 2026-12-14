#ifndef ESP_LINK_H
#define ESP_LINK_H

#include <stdint.h>
#include <stdbool.h>

// 1 = send real values, 0 = send zeros
#define ESP_SEND_MOTORS  1
#define ESP_SEND_POWER   1   // INA228
#define ESP_SEND_IMU     1
#define ESP_SEND_CAN     1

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
} Robot_Telemetry_t;       // 116 bytes

// Commands from the ESP32 are single bytes
#define CMD_STOP        'S'
#define CMD_RESUME      'R'
#define CMD_CHARGE      'C'
#define CMD_MAINTENANCE 'M'

extern volatile bool    esp_stop_requested;
extern volatile uint8_t esp_last_command;

void ESP_Link_Task(void const *argument);

#endif