#include "motor_driver.h"

motor_model EDL05 = {
    .pos_max = 12.57, 
    .pos_min = -12.57, 
    .vel_max = 50.0, 
    .vel_min = -50.0, 
    .kp_max = 500.0, 
    .kp_min = 0.0, 
    .kd_max = 5.0, 
    .kd_min = 0.0, 
    .torque_max = 6.0, 
    .torque_min = -6.0, 
    .id = 0x02,
    .ch = 0,
};//EDL05电机参数配置

can_feedback_control_parse feedback_control[3][MOTOR_CNT] = {0};
can_feedback_frame feedback_read[3][MOTOR_CNT] = {0};
can_feedback_frame feedback_other[3][MOTOR_CNT] = {0};
motor_model *motor_map[3][MOTOR_CNT] = {0};

uint8_t motor_write(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, uint16_t index, uint8_t value)
{
    uint32_t id = (uint32_t)18 << 24 | 0x00FD << 8 | model->id;
    uint8_t data[8] = {0};

    data[0] = (uint8_t)(index & 0x00FF);
    data[1] = (uint8_t)(index >> 8);
    data[4] = value;

    return can_send(hfdcanx, id, data);
}

uint8_t motor_write_float(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, uint16_t index, float value)
{
    uint32_t id = (uint32_t)18 << 24 | 0x00FD << 8 | model->id;
    uint8_t data[8] = {0};
    uint8_t *p = (uint8_t *)&value;

    data[0] = (uint8_t)(index & 0x00FF);
    data[1] = (uint8_t)(index >> 8);
    data[4] = p[0];
    data[5] = p[1];
    data[6] = p[2];
    data[7] = p[3];

    return can_send(hfdcanx, id, data);
}

void floatToint(motor_model *model, float pos_tg, float vel_tg, float kp_tg, float kd_tg, float torque_tg, motor_target_q *tg)
{
    if (pos_tg < model->pos_min) pos_tg = model->pos_min;
    if (pos_tg > model->pos_max) pos_tg = model->pos_max;
    if (vel_tg < model->vel_min) vel_tg = model->vel_min;
    if (vel_tg > model->vel_max) vel_tg = model->vel_max;
    if (kp_tg  < model->kp_min)  kp_tg  = model->kp_min;
    if (kp_tg  > model->kp_max)  kp_tg  = model->kp_max;
    if (kd_tg  < model->kd_min)  kd_tg  = model->kd_min;
    if (kd_tg  > model->kd_max)  kd_tg  = model->kd_max;
    if (torque_tg < model->torque_min) torque_tg = model->torque_min;
    if (torque_tg > model->torque_max) torque_tg = model->torque_max;

    tg->pos = (uint16_t)((pos_tg + model->pos_max) / (model->pos_max * 2) * 0xFFFF);
    tg->vel = (uint16_t)((vel_tg + model->vel_max) / (model->vel_max * 2) * 0xFFFF);
    tg->kp = (uint16_t)(kp_tg / model->kp_max * 0xFFFF);
    tg->kd = (uint16_t)(kd_tg / model->kd_max * 0xFFFF);
    tg->torque = (uint16_t)((torque_tg + model->torque_max) / (model->torque_max * 2) * 0xFFFF);
}

uint8_t motor_control(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, float pos_tg, float vel_tg, float kp_tg, float kd_tg, float torque_tg, can_feedback_control_parse *feedbackx)
{
    uint8_t ch;

    if(hfdcanx->Instance == FDCAN1) ch = 0;
    else if (hfdcanx->Instance == FDCAN2) ch = 1;
    else if (hfdcanx->Instance == FDCAN3) ch = 2;
    feedbackx->communication_type = feedback_control[ch][model->id].communication_type;
    feedbackx->running_mode       = feedback_control[ch][model->id].running_mode;
    feedbackx->fault_code         = feedback_control[ch][model->id].fault_code;
    feedbackx->motor_canid        = feedback_control[ch][model->id].motor_canid;
    feedbackx->host_canid         = feedback_control[ch][model->id].host_canid;
    feedbackx->pos                = feedback_control[ch][model->id].pos;
    feedbackx->vel                = feedback_control[ch][model->id].vel;
    feedbackx->torque             = feedback_control[ch][model->id].torque;
    feedbackx->temp               = feedback_control[ch][model->id].temp;
    
    motor_target_q tg;
    floatToint(model, pos_tg, vel_tg, kp_tg, kd_tg, torque_tg, &tg);

    uint8_t data[8];
    data[0] = (uint8_t)(tg.pos >> 8);
    data[1] = (uint8_t)(tg.pos & 0xFF);
    data[2] = (uint8_t)(tg.vel >> 8);
    data[3] = (uint8_t)(tg.vel & 0xFF);
    data[4] = (uint8_t)(tg.kp >> 8);
    data[5] = (uint8_t)(tg.kp & 0xFF);
    data[6] = (uint8_t)(tg.kd >> 8);
    data[7] = (uint8_t)(tg.kd & 0xFF);

    uint32_t id = (uint32_t)1 << 24 | (uint32_t)tg.torque << 8 | model->id;

    return can_send(hfdcanx, id, data);

}

uint8_t motor_enable(FDCAN_HandleTypeDef *hfdcanx, motor_model *model)
{
    uint32_t id = (uint32_t)3 << 24 | (uint32_t)0x00FD << 8 | model->id;
    uint8_t zero[8] = {0};
    return can_send(hfdcanx, id, zero);
}

uint8_t motor_disable(FDCAN_HandleTypeDef *hfdcanx, motor_model *model)
{
    uint32_t id = (uint32_t)4 << 24 | (uint32_t)0x00FD << 8 | model->id;
    uint8_t zero[8] = {0};
    return can_send(hfdcanx, id, zero);
}

uint8_t motor_set_zero(FDCAN_HandleTypeDef *hfdcanx, motor_model *model)
{
    uint32_t id = (uint32_t)6 << 24 | (uint32_t)0x00FD << 8 | model->id;
    uint8_t data[8] = {0};
    data[0] = 1;
    return can_send(hfdcanx, id, data);
}

uint8_t motor_set_id(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, uint8_t new_id)
{
    uint32_t id = (uint32_t)7 << 24 | (uint32_t)new_id << 16 | (uint32_t)0x00FD << 8 | model->id;  
    uint8_t data[8] = {0};
    if(can_send(hfdcanx, id, data)==0)
    {
        model->id = new_id;
        return 0;
    }
    return 1;//设置失败返回1
}

uint8_t motor_set_mode(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, uint8_t mode)
{
    return motor_write(hfdcanx, model, 0x7005, mode);
}

uint8_t motor_set_velocity(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, float rad_s)
{
    return motor_write_float(hfdcanx, model, 0x700A, rad_s);
}

uint8_t motor_set_position_pp(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, float rad)
{
    return motor_write_float(hfdcanx, model, 0x7016, rad);
}

uint8_t motor_set_current(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, float amp)
{
    return motor_write_float(hfdcanx, model, 0x7006, amp);
}

uint8_t motor_save_param(FDCAN_HandleTypeDef *hfdcanx, motor_model *model)
{
    uint32_t id = (uint32_t)22 << 24 | (uint32_t)0x00FD << 8 | model->id;
    uint8_t data[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    return can_send(hfdcanx, id, data);
}

uint8_t motor_read_send(FDCAN_HandleTypeDef *hfdcanx, motor_model *model, uint8_t ch, uint16_t index)
{
    uint32_t id = (uint32_t)17 << 24 | (uint32_t)0x00FD << 8 | model->id;
    uint8_t data[8] = {0};

    data[0] = (uint8_t)(index & 0x00FF);
    data[1] = (uint8_t)(index >> 8);

    feedback_read[ch][model->id].state = 0;

    return can_send(hfdcanx, id, data);
}

uint8_t motor_read_parse(motor_model *model, uint8_t ch, uint16_t *index, uint32_t *value)
{
    uint8_t status;

    if (feedback_read[ch][model->id].state == 1)
    {
        *index = (uint16_t)(((uint16_t)feedback_read[ch][model->id].data[1] << 8) | feedback_read[ch][model->id].data[0]);

        *value = (uint32_t)feedback_read[ch][model->id].data[4] | ((uint32_t)feedback_read[ch][model->id].data[5] << 8) | ((uint32_t)feedback_read[ch][model->id].data[6] << 16) | ((uint32_t)feedback_read[ch][model->id].data[7] << 24);

        status = (uint8_t)((feedback_read[ch][model->id].id >> 16) & 0xFF);

        feedback_read[ch][model->id].state = 0;

        if (status != 0) return 2;
    }else
    {
        return 1;
    }

    return 0;
}


void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcanx, uint32_t RxFifo0IT)
{
    uint8_t ch;

    if(hfdcanx->Instance == FDCAN1) ch = 0;
    else if (hfdcanx->Instance == FDCAN2) ch = 1;
    else if (hfdcanx->Instance == FDCAN3) ch = 2;

    FDCAN_RxHeaderTypeDef RxHeader = {0};
    uint8_t data[8] = {0};
    while(HAL_FDCAN_GetRxMessage(hfdcanx, FDCAN_RX_FIFO0, &RxHeader, data) == HAL_OK)
    {
        uint8_t type = (uint8_t)((RxHeader.Identifier >> 24) & 0x1F);
        uint8_t canid = (uint8_t)((RxHeader.Identifier >> 8) & 0xFF);
        if(canid >= MOTOR_CNT) continue;
        motor_model *m = motor_map[ch][canid];
        if(m == NULL) continue;
        switch(type)
        {
            case 2:
            case 24:
            feedback_control[ch][canid].communication_type = (uint8_t)((RxHeader.Identifier >> 24) & 0x1F);
            feedback_control[ch][canid].running_mode       = (uint8_t)((RxHeader.Identifier >> 22) & 0x03);
            feedback_control[ch][canid].fault_code         = (uint8_t)((RxHeader.Identifier >> 16) & 0x3F);
            feedback_control[ch][canid].motor_canid        = (uint8_t)((RxHeader.Identifier >> 8) & 0xFF);
            feedback_control[ch][canid].host_canid         = (uint8_t)RxHeader.Identifier;

            feedback_control[ch][canid].pos    = (float)(((uint16_t)data[0] << 8) | data[1]) / 65535.0 * (m->pos_max * 2.0)    - m->pos_max;
            feedback_control[ch][canid].vel    = (float)(((uint16_t)data[2] << 8) | data[3]) / 65535.0 * (m->vel_max * 2.0)    - m->vel_max;
            feedback_control[ch][canid].torque = (float)(((uint16_t)data[4] << 8) | data[5]) / 65535.0 * (m->torque_max * 2.0) - m->torque_max;
            feedback_control[ch][canid].temp   = (float)(((uint16_t)data[6] << 8) | data[7]) * 0.1;
            continue;
            case 17:
            feedback_read[ch][canid].id = RxHeader.Identifier;
            for (uint8_t i = 0; i < 8; i++)
            {
                feedback_read[ch][canid].data[i] = data[i];
            }
            feedback_read[ch][canid].state = 1;
            continue;
            default:
            feedback_other[ch][canid].id = RxHeader.Identifier;
            for (uint8_t i = 0; i < 8; i++)
            {
                feedback_other[ch][canid].data[i] = data[i];
            }
            feedback_other[ch][canid].state = 1;
        }
    }       
};




