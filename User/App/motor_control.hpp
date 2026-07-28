/**
 * @file motor_control.hpp
 * @brief 步进电机控制类 — 速度开环 + 位置闭环 GOTO + 定时转动
 *
 * === 速度控制（开环）===
 *   motor.setSpeed(120);
 *   motor.setSpeed(-60);
 *   motor.stop();
 *
 * === 位置控制（编码器闭环）===
 *   motor.moveTo(90);             // 单圈就近到 90°（默认限速 120）
 *   motor.moveToEx(180, 200);     // 单圈就近到 180° 限速 200
 *   motor.moveAbs(90, 3, 60);     // 绝对：第3圈 90° 限速 60
 *   motor.timedMove(90, 2.0f);    // 2 秒内转到 90°
 *
 * === 读取 ===
 *   motor.speed();                // 实测 RPM
 *   motor.angle();                // 编码器角度 °
 *   motor.turns();                // 累计圈数
 *   motor.targetSpeed();          // 目标 RPM
 *   motor.isMoving();             // 运动中?
 *   motor.isDone();               // GOTO 到位?
 */

#ifndef __MOTOR_CONTROL_HPP__
#define __MOTOR_CONTROL_HPP__

#include "mt6816.h"
#include "speed_measure.h"

class MotorControl
{
public:
    MotorControl();
    void init();
    void measureTick(MT6816_Data *enc);  ///< 1ms: 测速 + 圈数追踪
    void controlTick(MT6816_Data *enc);  ///< 5ms: 控制逻辑

    /* ---- 速度 ---- */
    void setSpeed(float rpm);
    void stop();

    /* ---- 位置 ---- */
    void moveTo(float angle_deg, float max_rpm = 45.0f);      ///< 单圈就近
    void moveAbs(float angle_deg, int turns, float max_rpm);  ///< 绝对位置
    bool isDone() const;                                       ///< GOTO 到位?

    /* ---- 定时转动 ---- */
    void timedMove(float angle_deg, float duration_s);
    bool timedMoveDone() const;

    /* ---- 读取 ---- */
    float speed()        const { return sm_.actual_rpm; }
    float angle()        const { return lastAngle_; }   ///< 校准后角度 (0=上电位置)
    int   turns()        const { return totalTurns_; }
    float targetSpeed()  const { return targetRpm_; }
    bool  isMoving()     const { return mode_ != IDLE; }

private:
    enum Mode { IDLE, SPEED, GOTO, TIMED };

    SpeedMeasure sm_;
    Mode         mode_         = IDLE;
    float        targetRpm_    = 0.0f;
    float        lastAngle_    = 0.0f;
    int          totalTurns_   = 0;
    bool         turnsInit_    = false;
    float        zeroOffset_   = 0.0f;   ///< 上电零点偏移

    /* GOTO */
    float    gotoAbs_        = 0.0f;
    float    gotoMaxRpm_     = 45.0f;
    float    gotoCurRpm_     = 0.0f;
    uint32_t gotoDoneTicks_  = 0;

    /* Timed (轨迹跟踪) */
    uint32_t timedTicks_     = 0;
    uint32_t timedTotalTicks_= 0;
    float    timedStartPos_  = 0.0f;  // 起始绝对位置
    float    timedTargetAbs_ = 0.0f;  // 目标绝对位置
    float    timedMaxRpm_    = 0.0f;

    static constexpr float KP          = 2.0f;
    static constexpr float ACCEL       = 10.0f;   // 2000 RPM/s²
    static constexpr float MIN_RPM     = 5.0f;
    static constexpr float STOP_THRES  = 0.15f;
    static constexpr float BACK_THRES  = 1.0f;
    static constexpr uint32_t DONE_TICKS = 120;   // 600ms
};

#endif /* __MOTOR_CONTROL_HPP__ */
