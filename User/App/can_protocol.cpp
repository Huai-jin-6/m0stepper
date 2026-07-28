/**
 * @file can_protocol.cpp
 * @brief CAN 协议类实现 — 指令解析 + 状态上报
 */

#define CAN_USE_IRQ 1

#include "can_protocol.hpp"
#include "motor_control.hpp"
#include "bsp_can.hpp"
#include "bsp_uart.h"
#include "flash_id.h"
#include "stepper_motor.h"

CanProtocol::CanProtocol(MotorControl &motor, uint8_t id)
    : motor_(motor), motorId_(id)
{}

void CanProtocol::init()
{
    bsp_can.init(BspCan::NORMAL);
#if CAN_USE_IRQ
    bsp_can.enableIrq();
#endif
}

void CanProtocol::tick()
{
    tick_++;

#if !CAN_USE_IRQ
    bsp_can.recvPoll();
#endif

    /* ---- 收指令 ---- */
    uint32_t id; uint8_t d[8], len;
    while (bsp_can.recvRead(&id, d, &len))
    {
        rxCnt_++;
        // bsp_uart_printf CAN RX 太慢(5ms)，锁内禁用，只在定时调试时打开

        if ((id == cmdId() || id == CAN_BROADCAST_ID) && len >= 8)
        {
            /* 广播多电机命令：各取各的槽位 */
            if (id == CAN_BROADCAST_ID && d[0] == CMD_MULTI) {
                handleMulti(d);
                continue;  /* 广播不回复，继续收下一帧 */
            }
            int16_t p1 = (d[1]<<8)|d[2], p2 = (d[3]<<8)|d[4];

            switch (d[0])
            {
                case CMD_SPEED:
                    motor_.setSpeed(p1 / 10.0f);
                    break;

                case CMD_POSITION:
                    if (p2 != 0)
                        motor_.moveAbs(p1 / 100.0f, p2, (int16_t)((d[5]<<8)|d[6]));
                    else
                        motor_.moveTo(p1 / 100.0f, (float)(int16_t)((d[5]<<8)|d[6]));
                    break;

                case CMD_TIMED:
                    motor_.timedMove(p1 / 100.0f, (float)p2 / 1000.0f);
                    break;

                case CMD_STOP:
                    motor_.stop();
                    break;

                case CMD_ENABLE:
                    stepper_enable(p1 != 0);
                    break;

                case CMD_SET_ID:
                    if (id != CAN_BROADCAST_ID && p1 >= 1 && p1 <= 8) {
                        flash_write_id((uint8_t)p1);
                        bsp_uart_printf("ID changed: %d -> %d\r\n",
                                        motorId_, p1);
                        motorId_ = (uint8_t)p1;
                    }
                    break;

                case CMD_QUERY:
                    if (id != CAN_BROADCAST_ID) {  /* 广播不回复 */
                        int16_t a = (int16_t)(motor_.angle() * 100.0f);
                        int16_t s = (int16_t)(motor_.speed() * 10.0f);
                        int16_t t = (int16_t)motor_.turns();
                        uint8_t st = motor_.isDone()     ? STAT_DONE :
                                     motor_.isMoving() ? STAT_MOVING : STAT_IDLE;

                        switch (p1)
                        {
                            case 0x01: a = (int16_t)(motor_.angle() * 100.0f); s = 0; t = 0; break;
                            case 0x02: a = 0; s = (int16_t)(motor_.speed() * 10.0f); t = 0; break;
                            case 0x03: a = 0; s = 0; t = (int16_t)motor_.turns();    break;
                            default: break;
                        }
                        sendStatus(a, s, t, st);
                    }
                    break;
            }
        }
    }

    /* ---- 状态上报: GOTO 完成发一次, 速度模式每 2s, QUERY 即时回 ---- */
    static bool wasDone = false, wasMoving = false;

    bool nowDone   = motor_.isDone();
    bool nowMoving = motor_.isMoving();

    if (!wasDone && nowDone) {             /* GOTO 刚完成 */
        sendStatus((int16_t)(motor_.angle() * 100.0f),
                   (int16_t)(motor_.speed() * 10.0f),
                   (int16_t)motor_.turns(), STAT_DONE);
    }
    if (wasMoving && !nowMoving) {         /* 速度/定时刚停 */
        sendStatus((int16_t)(motor_.angle() * 100.0f), 0,
                   (int16_t)motor_.turns(), STAT_IDLE);
    }
    if (nowMoving && (tick_ % 2000) == 0) { /* 运动中每 2s 报一次 */
        sendStatus((int16_t)(motor_.angle() * 100.0f),
                   (int16_t)(motor_.speed() * 10.0f),
                   (int16_t)motor_.turns(), STAT_MOVING);
    }
    wasDone   = nowDone;
    wasMoving = nowMoving;
}

void CanProtocol::handleMulti(const uint8_t d[8])
{
    uint8_t  sub = d[1];
    int offset = 2 + (motorId_ - 1) * 2;
    if (offset > 6) return;  /* 仅支持 ID 1~3 */
    int16_t param = (d[offset] << 8) | d[offset + 1];
    if (param == MULTI_SKIP) return;  /* 不控制本机 */

    switch (sub)
    {
        case CMD_SPEED:    motor_.setSpeed(param / 10.0f); break;
        case CMD_POSITION: motor_.moveTo(param / 100.0f, 0); break;
        case CMD_STOP:     motor_.stop(); break;
        case CMD_ENABLE:   stepper_enable(param != 0); break;
        default: break;
    }
}

void CanProtocol::sendStatus(int16_t ang_x100, int16_t spd_x10, int16_t turns,
                              uint8_t stat)
{
    uint8_t tx[8];
    tx[0] = stat;
    tx[1] = ang_x100 >> 8;   tx[2] = ang_x100;
    tx[3] = spd_x10  >> 8;   tx[4] = spd_x10;
    tx[5] = turns     >> 8;   tx[6] = turns;
    tx[7] = 0;  /* 无校验 */
    bsp_can.send(statId(), tx, 8);
}
