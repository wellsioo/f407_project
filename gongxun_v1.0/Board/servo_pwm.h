#ifndef GX_SERVO_PWM_H
#define GX_SERVO_PWM_H
#include <stdbool.h>
#include <stdint.h>

/* Board socket identifiers, independent of the eventual servo roles. */
typedef enum { PWM_CN2, PWM_CN13, PWM_CN3, PWM_U17, PWM_COUNT } PwmPort;
bool Servo_Pulse(PwmPort port, uint16_t us, uint32_t now);
void Servo_Poll(uint32_t now);
void Servo_Stop(void);
#endif
