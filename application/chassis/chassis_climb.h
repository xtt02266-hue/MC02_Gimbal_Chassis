#ifndef CHASSIS_CLIMB_H
#define CHASSIS_CLIMB_H

#include <stdint.h>
#include "robot_def.h"

/* 预留双路测距模块数据结构 (后续接入 UART/I2C/CAN ToF 时直接通过 ChassisClimbFeedRange 喂数) */
typedef struct
{
    float left_mm;      // 左侧测距值 (mm)
    float right_mm;     // 右侧测距值 (mm)
    uint8_t left_valid; // 1: 左测距有效
    uint8_t right_valid;// 1: 右测距有效
    float update_ms;    // 最近一次更新时间戳 (DWT ms)
} Climb_Range_Data_s;

/**
 * @brief 初始化双 DM8009P 登阶关节电机 (挂载于 hcan3, 上电默认无力)
 */
void ChassisClimbInit(void);

/**
 * @brief 停机无力保护 (右拨杆打下/急停时调用, 同步轨迹给定到当前位置并复位故障锁存)
 */
void ChassisClimbStop(Chassis_Upload_Data_s *feedback);

/**
 * @brief 常态平地行驶腿部维持 (低力矩上限斜坡归位并保持在收纳位)
 */
void ChassisClimbHold(Chassis_Upload_Data_s *feedback);

/**
 * @brief 登阶模式核心更新 (与四轮麦轮同周期 200Hz 同步运行)
 *
 * @param cmd      来自 robot_cmd 的底盘控制指令
 * @param vx       底盘系前进速度指针 (登阶模式可根据状态叠加辅助轮速或清零)
 * @param vy       底盘系横移速度指针 (登阶模式按 climb_vy_scale 抑制横移防掰腿)
 * @param wz       底盘旋转速度指针 (登阶模式闭环对正或锁零)
 * @param feedback 回传给 robot_cmd 的底盘状态 (climb_state / leg_deformed)
 */
void ChassisClimbUpdate(const Chassis_Ctrl_Cmd_s *cmd,
                        float *vx,
                        float *vy,
                        float *wz,
                        Chassis_Upload_Data_s *feedback);

/**
 * @brief 预留接口: 写入两路测距传感器最新数据 (供后续自动登阶状态机消费)
 */
void ChassisClimbFeedRange(float left_mm, float right_mm, uint8_t left_valid, uint8_t right_valid);

#endif /* CHASSIS_CLIMB_H */
