/**
 * @file m0stepper_host.h
 * @brief 主控端 CAN 电机控制库（纯 C，单头文件）
 *
 * 用法:
 *   1. 在你的主控工程里 #include "m0stepper_host.h"
 *   2. 初始化: m0stepper_bind(CAN_Send);   // 绑定你的 CAN 发送函数
 *   3. 调用:
 *        m0st_set_speed(1, 60);            // 电机1 正转 60 RPM
 *        m0st_move_to(1, 90, 45);          // 电机1 转到 90° 限速45
 *        m0st_enable(1, true);             // 电机1 使能
 *        m0st_stop(1);                     // 电机1 停止
 */

#ifndef __M0STEPPER_HOST_H__
#define __M0STEPPER_HOST_H__

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  协议常量
 * ================================================================ */

enum {
    M0ST_CMD_SPEED    = 0x01,
    M0ST_CMD_POSITION = 0x02,
    M0ST_CMD_STOP     = 0x03,
    M0ST_CMD_ENABLE   = 0x04,
    M0ST_CMD_QUERY    = 0x05,
    M0ST_CMD_TIMED    = 0x06,
    M0ST_CMD_SET_ID   = 0x07,
};

enum {
    M0ST_QUERY_ALL    = 0x00,
    M0ST_QUERY_ANGLE  = 0x01,
    M0ST_QUERY_SPEED  = 0x02,
    M0ST_QUERY_TURNS  = 0x03,
};

enum {
    M0ST_STAT_IDLE   = 0,
    M0ST_STAT_MOVING = 1,
    M0ST_STAT_DONE   = 2,
    M0ST_STAT_ERROR  = 3,
};

/* ================================================================
 *  发送函数指针（主控初始化时绑定一次）
 * ================================================================ */

/** CAN 发送函数类型: send(id, data, len) */
typedef void (*m0stepper_send_fn)(uint32_t id, const uint8_t *data, uint8_t len);

static m0stepper_send_fn g_m0st_send = NULL;

/** 绑定 CAN 发送函数。传入你的 CAN_Send（或封装后的函数） */
static inline void m0stepper_bind(m0stepper_send_fn fn)
{
    g_m0st_send = fn;
}

/* ================================================================
 *  CAN 帧构建
 * ================================================================ */

/** XOR(B0~B6) */
static inline uint8_t m0st_checksum(const uint8_t d[8])
{
    return d[0] ^ d[1] ^ d[2] ^ d[3] ^ d[4] ^ d[5] ^ d[6];
}

/** 打包 int16 大端到 buf[pos] */
static inline void m0st_pack_i16(uint8_t *buf, int pos, int16_t v)
{
    buf[pos]   = (uint8_t)(v >> 8);
    buf[pos+1] = (uint8_t)v;
}

/** 构建 8 字节命令帧 */
static inline void m0st_build(uint8_t d[8],
                              uint8_t cmd, int16_t p1, int16_t p2, int16_t p3)
{
    d[0] = cmd;
    m0st_pack_i16(d, 1, p1);
    m0st_pack_i16(d, 3, p2);
    m0st_pack_i16(d, 5, p3);
    d[7] = 0;
}

/* ================================================================
 *  API: 电机控制命令
 *
 *  每个函数两个参数 (motor_id, ...)
 *    motor_id: 电机设备号 1~N
 *    CAN ID 自动计算: 命令=0x300+N, 状态=0x400+N
 * ================================================================ */

/* ---- 速度控制 ---- */

/** 速度控制（开环）
 *  @param motor_id  电机号 (1~N)
 *  @param rpm       目标转速 RPM，正=正转，负=反转
 */
static inline void m0st_set_speed(uint8_t motor_id, float rpm)
{
    uint8_t d[8];
    m0st_build(d, M0ST_CMD_SPEED, (int16_t)(rpm * 10.0f), 0, 0);
    g_m0st_send(0x300 + motor_id, d, 8);
}

/* ---- 位置控制 ---- */

/** 绝对位置控制（闭环 P）
 *  @param motor_id  电机号
 *  @param angle_deg 目标角度 0°~360°
 *  @param turns     目标圈数（可正可负）
 *  @param max_rpm   最大转速 RPM（0=默认45）
 */
static inline void m0st_move_abs(uint8_t motor_id,
                                 float angle_deg, int16_t turns, float max_rpm)
{
    uint8_t d[8];
    m0st_build(d, M0ST_CMD_POSITION,
               (int16_t)(angle_deg * 100.0f), turns, (int16_t)max_rpm);
    g_m0st_send(0x300 + motor_id, d, 8);
}

/** 单圈就近位置控制（闭环 P, 最多走 180°）
 *  @param motor_id  电机号
 *  @param angle_deg 目标角度 0°~360°
 *  @param max_rpm   最大转速 RPM（0=默认45）
 */
static inline void m0st_move_to(uint8_t motor_id,
                                float angle_deg, float max_rpm)
{
    m0st_move_abs(motor_id, angle_deg, 0, max_rpm);  /* turns=0 → 固件走就近路径 */
}

/** 定时转动到目标角度 (匀速)
 *  @param motor_id    电机号
 *  @param angle_deg   目标角度 0°~360°
 *  @param duration_s  时长 (秒)
 */
static inline void m0st_timed_move(uint8_t motor_id,
                                   float angle_deg, float duration_s)
{
    uint8_t d[8];
    m0st_build(d, M0ST_CMD_TIMED,
               (int16_t)(angle_deg * 100.0f), (int16_t)(duration_s * 1000.0f), 0);
    g_m0st_send(0x300 + motor_id, d, 8);
}

/** 设定设备 ID（写 Flash 后自动重启，掉电不丢）
 *  @param motor_id   电机号（当前 ID）
 *  @param new_id     新设备号 1~8
 */
static inline void m0st_set_id(uint8_t motor_id, uint8_t new_id)
{
    uint8_t d[8];
    m0st_build(d, M0ST_CMD_SET_ID, new_id, 0, 0);
    g_m0st_send(0x300 + motor_id, d, 8);
}

/* ---- 停止 ---- */

static inline void m0st_stop(uint8_t motor_id)
{
    uint8_t d[8];
    m0st_build(d, M0ST_CMD_STOP, 0, 0, 0);
    g_m0st_send(0x300 + motor_id, d, 8);
}

/* ---- 使能/失能 ---- */

/** 使能/失能驱动器
 *  @param on  true=使能(PA25低), false=失能(PA25高)
 */
static inline void m0st_enable(uint8_t motor_id, bool on)
{
    uint8_t d[8];
    m0st_build(d, M0ST_CMD_ENABLE, on ? 1 : 0, 0, 0);
    g_m0st_send(0x300 + motor_id, d, 8);
}

/* ---- 查询 ---- */

/** 查询电机状态（发完立刻收一帧回复）
 *  @param motor_id  电机号
 *  @param sub       查询码: 0=全状态, 1=仅角度, 2=仅速度, 3=仅圈数
 */
static inline void m0st_query(uint8_t motor_id, uint8_t sub)
{
    uint8_t d[8];
    m0st_build(d, M0ST_CMD_QUERY, sub, 0, 0);
    g_m0st_send(0x300 + motor_id, d, 8);
}

/* ================================================================
 *  API: 状态帧解析
 *
 *  主控收到 CAN ID 0x200+N 的帧后调 m0st_parse_status() 解析
 * ================================================================ */

/** 电机状态数据 */
typedef struct {
    uint8_t state;      /* 0=空闲 1=运动中 2=到位 3=故障 */
    float   angle_deg;  /* 当前角度 ° */
    float   rpm;        /* 当前转速 RPM */
    int16_t turns;      /* 累计圈数 */
    bool    ck_ok;      /* 校验和正确？ */
} M0Stepper_Status;

/** 解析状态帧
 *  @param data  收到的 8 字节 CAN 数据
 *  @param st    输出状态结构体
 */
static inline void m0st_parse_status(const uint8_t d[8], M0Stepper_Status *st)
{
    st->ck_ok = true;  /* 不校验 */
    st->state = d[0];
    st->angle_deg = (float)((int16_t)((d[1]<<8)|d[2])) / 100.0f;
    st->rpm       = (float)((int16_t)((d[3]<<8)|d[4])) / 10.0f;
    st->turns     = (int16_t)((d[5]<<8)|d[6]);
}

/** 快捷：判断电机是否到位 */
static inline bool m0st_is_done(const M0Stepper_Status *st)
{
    return st->ck_ok && st->state == M0ST_STAT_DONE;
}

/** 快捷：判断电机是否运动中 */
static inline bool m0st_is_moving(const M0Stepper_Status *st)
{
    return st->ck_ok && st->state == M0ST_STAT_MOVING;
}

/* ================================================================
 *  多电机广播控制 (CMD_MULTI=0x08, CAN ID=0x300)
 *
 *  一帧同时控制最多 3 台电机，各取各的参数。
 *  NaN 表示跳过该电机不控制。
 * ================================================================ */

#define M0ST_MULTI_SKIP  ((int16_t)0x8000)

/** 多电机命令底层发送
 *  @param sub  子命令: 0x01=SPEED, 0x02=POSITION, 0x03=STOP, 0x04=ENABLE
 *  @param p1~p3  电机1~3的参数, M0ST_MULTI_SKIP=跳过
 */
static inline void m0st_multi_send(uint8_t sub, int16_t p1, int16_t p2, int16_t p3)
{
    uint8_t d[8];
    d[0] = 0x08;
    d[1] = sub;
    m0st_pack_i16(d, 2, p1);
    m0st_pack_i16(d, 4, p2);
    m0st_pack_i16(d, 6, p3);
    g_m0st_send(0x300, d, 8);
}

/** 多电机速度: rpm1/rpm2/rpm3 传 NaN 跳过 */
static inline void m0st_multi_speed(float rpm1, float rpm2, float rpm3)
{
    m0st_multi_send(M0ST_CMD_SPEED,
        isnan(rpm1) ? M0ST_MULTI_SKIP : (int16_t)(rpm1 * 10.0f),
        isnan(rpm2) ? M0ST_MULTI_SKIP : (int16_t)(rpm2 * 10.0f),
        isnan(rpm3) ? M0ST_MULTI_SKIP : (int16_t)(rpm3 * 10.0f));
}

/** 多电机就近位置: ang1/ang2/ang3 传 NaN 跳过 */
static inline void m0st_multi_move_to(float ang1, float ang2, float ang3)
{
    m0st_multi_send(M0ST_CMD_POSITION,
        isnan(ang1) ? M0ST_MULTI_SKIP : (int16_t)(ang1 * 100.0f),
        isnan(ang2) ? M0ST_MULTI_SKIP : (int16_t)(ang2 * 100.0f),
        isnan(ang3) ? M0ST_MULTI_SKIP : (int16_t)(ang3 * 100.0f));
}

/** 多电机停止: m1/m2/m3=true 停止, false 跳过 */
static inline void m0st_multi_stop(bool m1, bool m2, bool m3)
{
    m0st_multi_send(M0ST_CMD_STOP,
        m1 ? 0 : M0ST_MULTI_SKIP,
        m2 ? 0 : M0ST_MULTI_SKIP,
        m3 ? 0 : M0ST_MULTI_SKIP);
}

/** 多电机使能: en1/en2/en3 = 1使能, 0失能, -1跳过 */
static inline void m0st_multi_enable(int en1, int en2, int en3)
{
    m0st_multi_send(M0ST_CMD_ENABLE,
        en1 < 0 ? M0ST_MULTI_SKIP : (en1 ? 1 : 0),
        en2 < 0 ? M0ST_MULTI_SKIP : (en2 ? 1 : 0),
        en3 < 0 ? M0ST_MULTI_SKIP : (en3 ? 1 : 0));
}

#ifdef __cplusplus
}
#endif

#endif /* __M0STEPPER_HOST_H__ */
