// Motor controller app

#include "motor.h"

#include <stdbool.h>
#include <math.h>
#include <stdio.h>

// Uncomment to print every keypad press on the SWV console
// #define MOTOR_DEBUG

#include "display.h"
#include "touchpad.h"
#include "gpio.h"
#include "timer.h"
#include "adc.h"
#include "systick.h"
#include "touchpad.h"

// GPIO pins
// Refer to Lab User's Guide
static const Pin_t AI1  = {GPIOB, 10};  // Pin PB10 -> Motor driver AI1
static const Pin_t AI2  = {GPIOB, 11};  // Pin PB11 -> Motor driver AI2
static const Pin_t STBY = {GPIOE, 15};  // Pin PE15 -> Motor driver STBY
static const Pin_t EncA = {GPIOB,  0};  // Pin PB0  <- Rotary encoder A
static const Pin_t EncB = {GPIOB,  1};  // Pin PB1  <- Rotary encoder B

// Analog-to-digital converter for potentiometer
// Refer to Lab User's Guide and MCU datasheet
static const ADCInput_t Pot = {ADC1, 1, {GPIOC, 0}};  // ADC1 Chan1 <- PC0

// Timer channels
// Refer to Lab User's Guide and MCU datasheet
static const TimerIO_t Motor = {TIM1, 1, {GPIOE, 9}, 1};  // Timer1 Chan1 -> PE9 AF1

// Timer period
#define PWM_PSC (100 - 1)  // Pre-scaler
#define PWM_ARR (240 - 1)  // Auto-reload
#define PWM_RCR ( 50 - 1)  // Repetition count

// Speed measurement constants (Lab User's Guide)
#define SYSTEM_CLOCK_HZ  48000000.0f  // System clock frequency (see systick.h)
#define ENCODER_PPR      11.0f        // Pulses per motor-shaft revolution, per encoder
#define GEAR_RATIO       34.0f        // Motor : output shaft gear ratio (34:1)
#define NUM_ENCODERS      2.0f        // Counting pulses from encoders A and B

#define MAX_SPEED 350.0
static enum { CW=0, CCW=1 } direction = CCW;     // Clockwise or counter-clockwise
static enum { OL=0, CL=1, CLT=2 } loopMode = OL; // Open/closed loop (w/ tuning)

// Touchpad key codes returned by TouchInput() (Press_t enum from touchpad.h)
#define KEY_CW      N1   // Pad 1: clockwise
#define KEY_KP_UP   N2   // Pad 2: Kp up
#define KEY_KI_UP   N3   // Pad 3: Ki up
#define KEY_CCW     N4   // Pad 4: counter-clockwise
#define KEY_KP_DOWN N5   // Pad 5: Kp down
#define KEY_KI_DOWN N6   // Pad 6: Ki down
#define KEY_OL      N7   // Pad 7: open loop
#define KEY_CL      N8   // Pad 8: closed loop
#define KEY_CLT     N9   // Pad 9: closed loop tuning
#define KEY_CLEAR   N0   // Pad 0: Kp <- 0, Ki <- 0

static float rpmScalingFactor;
static float desiredRPM = 0;
static float errorRpm;
static float error = 0;
static float errorRpmSum = 0;
static float errorSum = 0;

// PI controller parameters
// Note: Update defaults for Np and Ni after tuning
// Kp = Np * dp
int   Np = 5;
float dp = 0.1;
// Ki = Ni * di
int   Ni = 5;
float di = 0.001;

uint32_t pulsesA        = 0;
uint32_t pulsesB        = 0;
uint32_t timerCount     = 0;
uint32_t totalPulses    = 0;
uint32_t prevTimerCount = 0;

// Interrupt callback functions
static void CallbackMotor(void);
static void CallbackEncA(void);
static void CallbackEncB(void);

// Change motor direction
// Refer to motor driver datasheet and use your GPIO driver
// TB6612FNG truth table (STBY = H, PWM = H):
//   AIN1 AIN2 | Mode
//    H    L   | CW
//    L    H   | CCW
//    H    H   | Short brake
//    L    L   | Stop (high impedance)
void MotorDirection(int dir) {
    if (dir == CW) {
        // Clockwise
        GPIO_Output(AI1, HIGH);
        GPIO_Output(AI2, LOW);
    }
    else {
        // Counter-clockwise
        GPIO_Output(AI1, LOW);
        GPIO_Output(AI2, HIGH);
    }
}

// Initialize app
void Init_Motor (void) {

    FPU_Enable();

    ADC_Enable(Pot);

    // Configure GPIO pins
    // Refer to motor controller datasheet.  Start in short brake, regardless of PWM state.
    // Register callbacks for rotary encoder inputs

    // Motor driver control outputs: AI1 = AI2 = HIGH -> short brake, STBY = HIGH
    // (output levels are written before the pins become outputs -> no glitch)
    GPIO_Enable(AI1);
    GPIO_Enable(AI2);
    GPIO_Enable(STBY);
    GPIO_Output(AI1, HIGH);
    GPIO_Output(AI2, HIGH);
    GPIO_Output(STBY, HIGH);
    GPIO_Mode(AI1, OUTPUT);
    GPIO_Mode(AI2, OUTPUT);
    GPIO_Mode(STBY, OUTPUT);

    // Rotary encoder inputs: count rising edges with GPIO (EXTI) interrupts
    GPIO_Enable(EncA);
    GPIO_Enable(EncB);
    GPIO_Mode(EncA, INPUT);
    GPIO_Mode(EncB, INPUT);
    GPIO_Callback(EncA, CallbackEncA, RISE);
    GPIO_Callback(EncB, CallbackEncB, RISE);

    TimerEnable(Motor);
    TimerPeriod(Motor, PWM_PSC, PWM_ARR, PWM_RCR);
    TimerMode(Motor, OUTCMP, PWM1);
    TimerCallback(Motor, CallbackMotor, UP);
    TimerStart(Motor, OUTCMP);

    MotorDirection(direction);

    // Refer to Lab Manual section on Speed Measurement
    //
    // Timer update frequency (3 cascaded counters, each register holds N-1):
    //   f_UP = f_SYSCLK / ((PSC+1) * (ARR+1) * (RCR+1))
    //        = 48 000 000 / (100 * 240 * 50) = 40 Hz
    //
    // Pulses per output-shaft revolution, counting both encoders:
    //   PPR  = 11 pulses/rev * 34 (gear ratio) * 2 (encoders) = 748
    //
    // rpmScalingFactor = f_UP / PPR * 60 s/min = 40 / 748 * 60 = 3.20855614973
    rpmScalingFactor = (SYSTEM_CLOCK_HZ /
                        ((float)(PWM_PSC + 1) * (float)(PWM_ARR + 1) * (float)(PWM_RCR + 1)))
                     / (ENCODER_PPR * GEAR_RATIO * NUM_ENCODERS)
                     * 60.0f;
}

// Execute app
void Task_Motor (void) {

    float motorDrivePercentage = (float)ADC_Read(Pot) / 4096.0;
    desiredRPM = motorDrivePercentage * MAX_SPEED;

    if (timerCount-prevTimerCount > 0) {
        float measuredRPM = (float)totalPulses*rpmScalingFactor;

        if (loopMode == OL) {
            TimerOutput(Motor, (uint16_t) (motorDrivePercentage * (float)(PWM_ARR + 1)));

            // Display status for Open Loop mode
            DisplayPrint(MOTOR, 0, " OL     %3d %%", (int)(motorDrivePercentage*100));
            DisplayPrint(MOTOR, 1, "%cCW     %3d RPM", direction == CCW ? 'C' : ' ', (int)measuredRPM);
        }

        else {
            // Closed Loop control

            float Kp = (float)Np * dp;
            float Ki = (float)Ni * di;

            errorRpm = desiredRPM - measuredRPM;
            if (Ki == 0)
                errorRpmSum = 0;
            else
                errorRpmSum += errorRpm;

            // Scale errorRpm to Timer CCR
            error    = errorRpm    / MAX_SPEED * (float)(PWM_ARR + 1);
            errorSum = errorRpmSum / MAX_SPEED * (float)(PWM_ARR + 1);

            // PI output, limited to the valid CCR range 0..ARR+1 (0..100 % duty)
            float u = Kp*error + Ki*errorSum;
            float uMax = (float)(PWM_ARR + 1);
            if (u > uMax || u < 0) {
                // Saturated: stop integrating (anti-windup) and clamp
                errorRpmSum -= errorRpm;
                u = u > uMax ? uMax : 0;
            }
            TimerOutput(Motor, (uint16_t)round(u));

            if (loopMode == CLT) {
                // Display status for Closed Loop mode /w tuning enabled
                //   "Kp:0.5   200 RPM"   <- Kp, desired speed
                //   "Ki:0.001 109 RPM"   <- Ki, measured speed
                DisplayPrint(MOTOR, 0, "Kp:%-5g %3d RPM", Kp, (int)desiredRPM);
                DisplayPrint(MOTOR, 1, "Ki:%-5g %3d RPM", Ki, (int)measuredRPM);
            }
            else {
                // Display status for normal Closed Loop mode
                //   " CL     200 RPM"    <- desired speed
                //   "CCW     140 RPM"    <- direction, measured speed
                DisplayPrint(MOTOR, 0, " CL     %3d RPM", (int)desiredRPM);
                DisplayPrint(MOTOR, 1, "%cCW     %3d RPM", direction == CCW ? 'C' : ' ', (int)measuredRPM);
            }
        }

        totalPulses = 0;
        prevTimerCount = timerCount;
    }

    // Touchpad controls
    Press_t key = TouchInput(MOTOR);
#ifdef MOTOR_DEBUG
    if (key != NONE)
        printf("Motor key: %d  Np=%d Ni=%d mode=%d\n", (int)key, Np, Ni, (int)loopMode);
#endif
    switch (key) {

    // Motor direction: update and apply
    case KEY_CW:
        direction = CW;
        MotorDirection(direction);
        break;
    case KEY_CCW:
        direction = CCW;
        MotorDirection(direction);
        break;

    // Controller operating mode
    // (integral sum is cleared so the new mode starts without stale error history)
    case KEY_OL:
        loopMode = OL;
        errorRpmSum = 0;
        break;
    case KEY_CL:
        loopMode = CL;
        errorRpmSum = 0;
        break;
    case KEY_CLT:
        loopMode = CLT;
        errorRpmSum = 0;
        break;

    // Controller tuning (must be in CLT mode to take effect)
    case KEY_KP_UP:
        if (loopMode == CLT)
            Np++;
        break;
    case KEY_KP_DOWN:
        if (loopMode == CLT && Np > 0)   // never below zero
            Np--;
        break;
    case KEY_KI_UP:
        if (loopMode == CLT)
            Ni++;
        break;
    case KEY_KI_DOWN:
        if (loopMode == CLT && Ni > 0)   // never below zero
            Ni--;
        break;
    case KEY_CLEAR:
        if (loopMode == CLT) {
            Np = 0;
            Ni = 0;
            errorRpmSum = 0;
        }
        break;

    default: break;
    }
}

// Timer 1 update
void CallbackMotor (void) {
    timerCount++;
    totalPulses = pulsesA+pulsesB;
    pulsesA = 0;
    pulsesB = 0;
}

// Rotary encoder A rising edge
void CallbackEncA (void) {
    pulsesA++;
}

// Rotary encoder B rising edge
void CallbackEncB (void) {
    pulsesB++;
}
