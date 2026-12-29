#ifndef GX_SERVO_PWM_H
#define GX_SERVO_PWM_H
#include <stdbool.h>
#include <stdint.h>

/* 插座从 0 编号。上位机显示的 1..4 在入口减一。 */
typedef enum { PWM_CN2, PWM_CN13, PWM_CN3, PWM_U17, PWM_COUNT } PwmPort;
#define PWM_RADAR PWM_CN2
#define PWM_CLAW  PWM_CN13
#define PWM_TRAY  PWM_CN3
#define SERVO_MIN_US 500U
#define SERVO_TRAY_MIN_US 200U
#define SERVO_MAX_US 3500U
void Servo_Configure(PwmPort port, uint16_t low, uint16_t high);
void Servo_LockAll(void);
bool Servo_Busy(void);
bool Servo_TimedBusy(void);
/* 本次上电若动过雷达，必须完成收回脉宽保持。无位置反馈，仍需目视确认。 */
bool Servo_RadarClear(uint16_t width, uint32_t wait_ms);
/* 最近一次成功下发的脉宽。active_mask 表示当前仍在输出的通道。 */
uint8_t Servo_Readback(uint16_t us[PWM_COUNT]);
bool Servo_Pulse(PwmPort port, uint16_t us, uint32_t now); /* 单路台架，1 秒 */
bool Servo_Hold(PwmPort port, uint16_t us);                /* 比赛，多路保持 */
void Servo_Poll(uint32_t now);
void Servo_Stop(void);
#endif
