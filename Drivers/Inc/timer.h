#ifndef TIMER_H_
#define TIMER_H_

#include <stdint.h>
#include "mcu.h"
#include "gpio.h"

// Timer input/output structure
typedef struct {
    TIM_TypeDef  *iface;  // Timer peripheral
    int           chan;   // Capture/compare channel number
    Pin_t         pin;    // Input/output pin
    int           af;     // Alternate function number
} TimerIO_t;

typedef enum {INCAP=0,                      OUTCMP=1} TimerMode_t;
typedef enum {FALL=0, RISE=1, PRI=0, SEC=2, TOG=0, PWM1=1, PWM2=2} TimerSelect_t;
typedef enum {UP=0, CC1=1, CC2=2, CC3=3, CC4=4} TimerFlag_t;

void TimerEnable(TimerIO_t timer);
void TimerMode(TimerIO_t timer, TimerMode_t mode, TimerSelect_t sel);
void TimerPeriod(TimerIO_t tio, uint16_t psc, uint16_t arr, uint16_t rcr);
void TimerOutput(TimerIO_t timer, uint16_t thresh);
uint16_t TimerInput(TimerIO_t timer);
void TimerCallback(TimerIO_t timer, void (*func)(void), TimerFlag_t flag);
void TimerStart(TimerIO_t timer, TimerMode_t mode);

#endif /* TIMER_H_ */
