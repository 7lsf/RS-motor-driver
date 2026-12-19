#ifndef __MOTOR_H__
#define __MOTOR_H__

#define MOTOR_CNT  3 //最大承载电机的通道的电机数大1 在电机id都是以顺序标定下
#include "main.h"
#include "motor_can.h"

extern motor_model EDL05;
extern can_feedback_control_parse feedback_control[3][MOTOR_CNT];//运控反馈帧解析 通道加id定位具体电机
extern can_feedback_frame feedback_read[3][MOTOR_CNT];//读参数反馈帧
extern can_feedback_frame feedback_other[3][MOTOR_CNT];//其它反馈帧
extern motor_model *motor_map[3][MOTOR_CNT];//定位电机类型 使用运控前需要先在电机对应处表明型号 用于回调解析

uint8_t motor_write(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, uint16_t index, uint8_t value);//写整参数

uint8_t motor_write_float(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, uint16_t index, float value);//写浮点参数

void floatToint(motor_model *model, float pos_tg, float vel_tg, float kp_tg, float kd_tg, float torque_tg, motor_target_q *tg);//目标值转换 motor_control内使用

uint8_t motor_control(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, float pos_tg, float vel_tg, float kp_tg, float kd_tg, float torque_tg, can_feedback_control_parse *feedbackx);//运控

uint8_t motor_enable(FDCAN_HandleTypeDef *hfdcanx, motor_model *model);//电机使能

uint8_t motor_disable(FDCAN_HandleTypeDef *hfdcanx, motor_model *model);//电机失能

uint8_t motor_set_zero(FDCAN_HandleTypeDef *hfdcanx, motor_model *model);//电机设零点

uint8_t motor_set_id(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, uint8_t new_id);//电机设id

uint8_t motor_set_mode(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, uint8_t mode);//改模式

uint8_t motor_set_velocity(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, float rad_s);//写速度模式参数

uint8_t motor_set_position_pp(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, float rad);//写位置模式参数

uint8_t motor_set_current(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, float amp);

uint8_t motor_save_param(FDCAN_HandleTypeDef *hfdcanx, motor_model *model);//保存参数

uint8_t motor_read_send(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, uint8_t ch, uint16_t index);//发读参数请求

uint8_t motor_read_parse(motor_model *model, uint8_t ch, uint16_t *index, uint32_t *value);//解析读回参数

#endif /* __MOTOR_APP_H__ */