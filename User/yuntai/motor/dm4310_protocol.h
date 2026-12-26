/**
 * dm4310_protocol.h — DM4310 MIT 协议编解码（纯计算，不碰 HAL，可主机测试）
 *
 * MIT 帧 8 字节：位置 16 位、速度 12 位、kp 12 位、kd 12 位、前馈力矩 12 位，高位在前。
 * 量程来自 gimbal_config.h。本工程用速度控制：kp = 0、kd = 速度增益、v_des = 速度指令、t_ff = 0。
 */
#ifndef __DM4310_PROTOCOL_H
#define __DM4310_PROTOCOL_H

#include <stdint.h>

#include "gimbal_config.h"

#define DM4310_RAD_TO_DEG           57.29577951308232f

/** float -> 协议无符号整数（超量程裁剪，与达妙官方例程一致） */
static inline uint16_t Dm4310_FloatToUint(float value, float min, float max, uint8_t bits)
{
    if (value < min)
    {
        value = min;
    }
    if (value > max)
    {
        value = max;
    }
    return (uint16_t)((value - min) * (float)((1UL << bits) - 1UL) / (max - min));
}

/** 协议无符号整数 -> float */
static inline float Dm4310_UintToFloat(uint16_t value, float min, float max, uint8_t bits)
{
    return min + (float)value * (max - min) / (float)((1UL << bits) - 1UL);
}

/** 解出的反馈帧（角度已换成度、角速度换成度/秒、力矩 Nm） */
typedef struct
{
    uint8_t motor_id;
    uint8_t state;
    float   angle_deg;
    float   speed_dps;
    float   torque_nm;
} Dm4310_Feedback_t;

/** 组 MIT 控制帧：position rad、velocity rad/s、kp/kd 按 MIT 量程、torque Nm；超量程自动裁剪 */
static inline void Dm4310_BuildMitFrame(uint8_t data[8], float position_rad, float velocity_rad_s,
                                        float kp, float kd, float torque_nm)
{
    uint16_t position = Dm4310_FloatToUint(position_rad, DM4310_P_MIN, DM4310_P_MAX, 16U);
    uint16_t velocity = Dm4310_FloatToUint(velocity_rad_s, DM4310_V_MIN, DM4310_V_MAX, 12U);
    uint16_t kp_uint = Dm4310_FloatToUint(kp, DM4310_KP_MIN, DM4310_KP_MAX, 12U);
    uint16_t kd_uint = Dm4310_FloatToUint(kd, DM4310_KD_MIN, DM4310_KD_MAX, 12U);
    uint16_t torque = Dm4310_FloatToUint(torque_nm, DM4310_T_MIN, DM4310_T_MAX, 12U);

    data[0] = (uint8_t)(position >> 8);
    data[1] = (uint8_t)position;
    data[2] = (uint8_t)(velocity >> 4);
    data[3] = (uint8_t)(((velocity & 0x0FU) << 4) | (kp_uint >> 8));
    data[4] = (uint8_t)kp_uint;
    data[5] = (uint8_t)(kd_uint >> 4);
    data[6] = (uint8_t)(((kd_uint & 0x0FU) << 4) | ((torque >> 8) & 0x0FU));
    data[7] = (uint8_t)torque;
}

/** 解 8 字节反馈帧；返回 1 = 解出（电机 ID 不匹配返回 0） */
static inline int Dm4310_DecodeFeedback(const uint8_t data[8], Dm4310_Feedback_t *feedback)
{
    uint16_t position;
    uint16_t velocity;
    uint16_t torque;

    feedback->motor_id = (uint8_t)(data[0] & 0x0FU);
    if (feedback->motor_id != (uint8_t)(DM4310_CAN_ID & 0x0FU))
    {
        return 0;
    }
    feedback->state = (uint8_t)(data[0] >> 4);

    position = (uint16_t)(((uint16_t)data[1] << 8) | (uint16_t)data[2]);
    velocity = (uint16_t)(((uint16_t)data[3] << 4) | ((uint16_t)data[4] >> 4));
    torque = (uint16_t)((((uint16_t)data[4] & 0x0FU) << 8) | (uint16_t)data[5]);

    feedback->angle_deg = Dm4310_UintToFloat(position, DM4310_P_MIN, DM4310_P_MAX, 16U) * DM4310_RAD_TO_DEG;
    feedback->speed_dps = Dm4310_UintToFloat(velocity, DM4310_V_MIN, DM4310_V_MAX, 12U) * DM4310_RAD_TO_DEG;
    feedback->torque_nm = Dm4310_UintToFloat(torque, DM4310_T_MIN, DM4310_T_MAX, 12U);
    return 1;
}

#endif /* __DM4310_PROTOCOL_H */
