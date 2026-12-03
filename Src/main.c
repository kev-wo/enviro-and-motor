// Main program

#include <stdio.h>
#include "display.h"
#include "touchpad.h"
#include "calc.h"
#include "gpio.h"



// Header files for drivers
#include "systick.h"
#include "i2c.h"
#include "spi.h"

// Header files for apps
#include "alarm.h"
#include "game.h"
#include "clock.h"
#include "enviro.h"
#include "motor.h"


int main(void)
{
    ConfigureSysClk();

    printf("Welcome to %c%c%c%c!\n", 67, 69, 71, 0xC0);

    // Initialize apps
    Init_Alarm();
    Init_Calc();
    Init_Game();
    Init_Clock();
    Init_Enviro();
    Init_Motor();


    StartSysTick();

    while (1) {
        // Run apps
        Task_Alarm();
        Task_Calc();//had to fix a bunch of this stuff despite it not being in lab manual
        Task_Game();
        Task_Clock();
        Task_Enviro();
        Task_Motor();


        //Hauskeeping
        UpdateIOExpanders();
        UpdateDisplay();
        ScanTouchpad();
        ServiceI2CRequests();
        ServiceSPIRequests();

        WaitForSysTick();
    }
}
