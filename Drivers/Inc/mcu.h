#ifndef MCU_H_
#define MCU_H_

// Microcontroller unit (MCU) selection
#define STM32           // Product line
#define STM32L5         // Family
#define STM32L552xx     // Sub-family
#define STM32L552ZETxQ  // Part number

#include "stm32l5xx.h"  // CMSIS device header file

// Enable the Floating Point Unit (FPU)
// CPACR bits [21:20] = CP10 and [23:22] = CP11 -> 0b11 = full access
static inline void FPU_Enable (void) {
    if (__FPU_PRESENT && __FPU_USED)
        SCB->CPACR |= 0b11 << 10*2 | 0b11 << 11*2;
}

#endif /* MCU_H_ */
