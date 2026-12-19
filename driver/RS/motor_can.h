#ifndef __MOTOR_MODEL_H__
#define __MOTOR_MODEL_H__

#include "main.h"

typedef struct {
    float pos_max;
    float pos_min;
    float vel_max;
    float vel_min;
    float kp_max;
    float kp_min;
    float kd_max;
    float kd_min;
    float torque_max;
    float torque_min;
    uint8_t id;
    uint8_t ch;
} motor_model;//电机型号参数列表

typedef struct {
    uint32_t id;
    uint8_t data[8];
    uint8_t state;
} can_feedback_frame;//反馈帧

typedef struct {
    uint8_t communication_type;
    uint8_t running_mode;
    uint8_t fault_code;
    uint8_t motor_canid;
    uint8_t host_canid;
    float pos;
    float vel;
    float torque;
    float temp;
} can_feedback_control_parse;//反馈帧解析

typedef struct {
    uint16_t pos;
    uint16_t vel;
    uint16_t kp;
    uint16_t kd;
    uint16_t torque;
} motor_target_q;//转换目标值类型

uint8_t fdcan_init(FDCAN_HandleTypeDef *hfdcanx);//fdcan外设初始化

uint8_t can_send(FDCAN_HandleTypeDef *hfdcanx, uint32_t id, uint8_t *data);//发帧

#endif /*__MOTOR_MODEL_H__*/