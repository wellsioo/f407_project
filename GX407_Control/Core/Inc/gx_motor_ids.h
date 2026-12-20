/**
 * @file gx_motor_ids.h
 * @brief USART3 实车地址。由树莓派端朝摄像头端看，左、右按车体定义。
 * @note 车体 +X 指向前置摄像头，+Y 向右。地址不决定电机正转方向。
 */
#pragma once
enum GxMotorId {
    GX_FRONT_LEFT  = 1,
    GX_FRONT_RIGHT = 2,
    GX_REAR_LEFT   = 3,
    GX_REAR_RIGHT  = 4,
    GX_ARM_YAW     = 5,  /**< 机械臂回转 */
    GX_ARM_LIFT    = 6,  /**< 夹爪升降 */
    GX_ARM_REACH   = 7   /**< 夹爪前后伸缩 */
};
