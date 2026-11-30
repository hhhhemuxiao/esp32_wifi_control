#pragma once
/*
 * drive_map.h — 全工程唯一的「方向 / 转动角度」映射定义（header-only）
 * -------------------------------------------------------
 * 以前网页（pages.h 的 JS）、固件方向表（vehicle_ctrl_submit_dir）、
 * ROS（ros_if.c）各写了一份差速公式，符号约定容易漂移。现在把运动学
 * 关系统一放在这里，三处都引用同一套定义：
 *
 *   【坐标与符号约定】
 *     v : 归一化线速度，前进 +1 / 后退 -1
 *     w : 归一化转向角速度，**右转为正**（与网页 turn 一致）
 *     L/R : 逻辑左右轮目标 r/min，正值 = 该轮驱动车体前进
 *     ROS angular.z : **左转为正**（REP-103），与 w 符号相反
 *
 *   【差速运动学】B=轮距，Rr=轮半径，uL/uR 为两轮线速度
 *     车体线速度  v_body = (uL + uR) / 2
 *     车体角速度  omega  = (uR - uL) / B      （REP-103 左转为正）
 *     转弯半径    R_turn = v_body / omega
 *   => 想右转就要 omega<0，即 uR<uL，也就是 L>R，故 w>0 时 L>R。
 *   => 归一化混合： L = (v + w)*V ,  R = (v - w)*V
 *      于是 (L-R)/(2V) = w，可以反算当前转向角速度（见 drive_map_turn_w）。
 *
 *   【物理映射层】逻辑 (L,R) 还要经过极性/通道校准才写给驱动器，
 *   因为两轮镜像安装时右轮「正转」可能是车体后退。见 drive_map_to_phys()。
 *
 * 本文件只用 static inline，不需要加到 CMakeLists.txt 的 SRCS。
 */

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

/* 运行时方向校准（上电默认值来自 config.h；网页 /calib 可在线改） */
typedef struct {
    bool invert_left;
    bool invert_right;
    bool swap;
} drive_calib_t;

#define DRIVE_CALIB_DEFAULT \
    { (MOTOR_LEFT_INVERT != 0), (MOTOR_RIGHT_INVERT != 0), (MOTOR_CHANNEL_SWAP != 0) }

static inline float drive_map_clamp1(float x)
{
    return x > 1.0f ? 1.0f : (x < -1.0f ? -1.0f : x);
}

/* 把 ±max_rpm 之外的速度截断，再四舍五入成 int16_t */
static inline int16_t drive_map_round_rpm(float x, int max_rpm)
{
    if (x >  (float)max_rpm) x =  (float)max_rpm;
    if (x < -(float)max_rpm) x = -(float)max_rpm;
    return (int16_t)(x >= 0 ? x + 0.5f : x - 0.5f);
}

/* ------------------------------------------------------------------ *
 *  1) 网页 / 语义方向：归一化 (v, w) -> 逻辑左右轮 rpm
 *     w 已由调用方乘好转向强度 DRIVE_TURN_GAIN，这里不再重复缩放。
 * ------------------------------------------------------------------ */
static inline void drive_map_mix(float v, float w, int max_rpm,
                                 int16_t *l, int16_t *r)
{
    v = drive_map_clamp1(v);
    w = drive_map_clamp1(w);
    *l = drive_map_round_rpm((v + w) * (float)max_rpm, max_rpm);
    *r = drive_map_round_rpm((v - w) * (float)max_rpm, max_rpm);
}

/* ------------------------------------------------------------------ *
 *  2) ROS：geometry_msgs/Twist 的物理差速模型
 *     angular.z > 0（左转）-> 右轮更快 -> 车左转。
 *     ROS_ANGULAR_SIGN 是现场方向校准开关，默认 +1 不改变标准语义。
 * ------------------------------------------------------------------ */
static inline void drive_map_ros_mix(float lin_mps, float ang_rps,
                                     float base_m, float radius_m,
                                     int max_rpm, int16_t *l, int16_t *r)
{
    float a   = ang_rps * ROS_ANGULAR_SIGN;
    float uL  = lin_mps - a * base_m * 0.5f;    /* 左轮线速度 m/s */
    float uR  = lin_mps + a * base_m * 0.5f;    /* 右轮线速度 m/s */
    /* m/s -> r/min : rpm = u / (2*pi*R) * 60 */
    const float k = 60.0f / (2.0f * 3.14159265f * radius_m);
    *l = drive_map_round_rpm(uL * k, max_rpm);
    *r = drive_map_round_rpm(uR * k, max_rpm);
}

/* ROS 角速度 -> 网页语义的 w（仅供日志/方向对照，右转为正） */
static inline float drive_map_ros_w(float ang_rps, float max_ang_rps)
{
    if (max_ang_rps <= 0.0f) return 0.0f;
    return drive_map_clamp1(-ROS_ANGULAR_SIGN * ang_rps / max_ang_rps);
}

/* ------------------------------------------------------------------ *
 *  3) 物理下发层：逻辑 (L,R) -> 实际写给 60FFh sub03 的 (L,R)
 *     swap 同时覆盖「左右通道接反」与「左右转整体反了」两种情况。
 *     默认 inv_right=1，抵掉镜像安装造成的右轮反相。
 * ------------------------------------------------------------------ */
static inline void drive_map_to_phys(int16_t l, int16_t r,
                                     const drive_calib_t *c,
                                     int16_t *pl, int16_t *pr)
{
    int16_t a = l, b = r;
    if (c->swap) { a = r; b = l; }
    if (c->invert_left)  a = (int16_t)-a;
    if (c->invert_right) b = (int16_t)-b;
    *pl = a;
    *pr = b;
}

/* 由左右轮速反推归一化转向角速度 w（右转为正），用于状态打印/网页显示 */
static inline float drive_map_turn_w(int16_t l, int16_t r, int max_rpm)
{
    if (max_rpm <= 0) return 0.0f;
    return drive_map_clamp1((float)((int)l - (int)r) / (2.0f * (float)max_rpm));
}
