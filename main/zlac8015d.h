#pragma once

#include <stdint.h>
#include <stdbool.h>

/* ZLAC8015D 电机驱动器控制 API（以速度模式为主，兼容位置/转矩对象） */

/* 初始化：NMT 启动 -> 设速度模式 -> 设加减速 -> 使能序列(06->07->0F)。
   成功返回 true。 */
bool motor_init(uint8_t node);

/* 设置目标速度（r/min）。left/right 范围 ±1000，超出会被钳位。
   使用 60FFh sub03 同步目标：低 16 位=左，高 16 位=右。 */
bool motor_set_speed(int16_t left_rpm, int16_t right_rpm);

/* 停机（控制字 0x06，释放使能但保持励磁） */
bool motor_stop(uint8_t node);

/* 急停（控制字 0x02，停止并保持使能）；之后用 motor_release_estop 解除 */
bool motor_estop(uint8_t node);
bool motor_release_estop(uint8_t node);

/* 清除故障（控制字 0x80） */
bool motor_clear_fault(uint8_t node);

/* 读状态字 6041h */
bool motor_read_status(uint8_t node, uint16_t *status_word);

/* 读故障码 603Fh（0x0000 表示无故障） */
bool motor_read_fault(uint8_t node, uint16_t *fault);

/* 读实际速度 606Ch sub03（低16=左，高16=右）。
   按快速上手说明，单位为 0.1 r/min；这里返回原始 int16，由调用方换算。 */
bool motor_read_speed(uint8_t node, int16_t *left_rpm_raw, int16_t *right_rpm_raw);
