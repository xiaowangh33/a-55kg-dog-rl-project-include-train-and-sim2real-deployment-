#pragma once
#ifndef _SOEM_DATA_SHM_H_
#define _SOEM_DATA_SHM_H_

#include <stdint.h>
#include <stddef.h>

/****共享内存结构体类型为： SOEM_MOTOR_DATA****/
// ====== variables / constants ======
constexpr int32_t MOTOR_COUNT = 12;
constexpr int32_t SEMID_COUNT = 1;

#pragma pack(push, 1)

typedef struct __attribute__((__packed__)) MOTOR_DATA {
    uint16_t status_word;
    int32_t actual_position;
    int16_t actual_torque;
    int8_t mode_display;
    uint16_t control_word;
    int8_t mode_of_operation;
    int16_t target_torque;
    uint8_t cia402_state;
    uint8_t enabled;
    uint8_t fault;
} MOTOR_DATA;

typedef struct __attribute__((__packed__)) SOEM_MOTOR_DATA {
    struct MOTOR_DATA motor_data[MOTOR_COUNT];
} SOEM_MOTOR_DATA;

#pragma pack(pop)

#endif // _SOEM_DATA_SHM_H_