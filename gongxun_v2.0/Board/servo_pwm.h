#ifndef GX_SERVO_PWM_H
#define GX_SERVO_PWM_H
#include <stdbool.h>
#include <stdint.h>

/* 插座从 0 编号。上位机显示的 1..4 在入口减一。 */
typedef enum { PWM_CN2, PWM_CN13, PWM_CN3, PWM_U17, PWM_COUNT } PwmPort;
void Servo_Configure(PwmPort port, uint16_t low, uint16_t high);
void Servo_LockAll(void);
bool Servo_Busy(void);
bool Servo_TimedBusy(void);
bool Servo_Pulse(PwmPort port, uint16_t us, uint32_t now); /* 单路台架，1 秒 */
bool Servo_Hold(PwmPort port, uint16_t us);                /* 比赛，多路保持 */
void Servo_Poll(uint32_t now);
void Servo_Stop(void);
#endif
