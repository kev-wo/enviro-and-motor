// ADC driver

#include "adc.h"

#include "gpio.h"

void ADC_Enable (ADCInput_t ai) {
    ADC_TypeDef *ADC = ai.iface;

    // Configure GPIO pin for analog
    // MODER = 0b11 (analog) disconnects the digital input buffer from the pin
    GPIO_Enable(ai.pin);
    GPIO_Mode(ai.pin, ANALOG);

    RCC->AHB2ENR |= RCC_AHB2ENR_ADCEN;          // Enable ADC clock
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;       // Enable SYSCFG clock
    RCC->CCIPR1 |= 1 << RCC_CCIPR1_ADCSEL_Pos;  // Select PLLADC1CLK

    ADC->CR &= ~ADC_CR_ADEN;     // Disable ADC
    ADC->CR &= ~ADC_CR_DEEPPWD;  // Disable deep power down

    ADC12_COMMON_NS->CCR &= ~ADC_CCR_PRESC;    // Clear prescaler
    ADC12_COMMON_NS->CCR |= ADC_CCR_CKMODE_1;  // Set clock to HCLK/1

    // 1 conversion, selected channel, discontinuous mode
    ADC->SQR1 = 0 << ADC_SQR1_L;
    ADC->SQR1 |= (ai.chan << ADC_SQR1_SQ1_Pos);
    ADC->CFGR |= ADC_CFGR_DISCEN;

    ADC->CR &= ~(ADC_CR_JADSTP | ADC_CR_ADSTP);
    ADC->CR &= ~(ADC_CR_JADSTART | ADC_CR_ADSTART | ADC_CR_ADDIS);
    ADC->CR |= ADC_CR_ADVREGEN;  // Enable ADC voltage regulator

    // The regulator needs ~20 us to start up before ADEN is allowed
    // (48 MHz core: 2000 loop iterations is well over 20 us)
    for (volatile int i = 0; i < 2000; i++) {}

    ADC->ISR = ADC_ISR_ADRDY;    // Clear ready flag
    ADC->CR |= ADC_CR_ADEN;      // Enable ADC

    // Wait (bounded, so a fault can never freeze the main loop) until ready
    for (volatile int t = 0; t < 100000 && !(ADC->ISR & ADC_ISR_ADRDY); t++) {}
}

// Read ADC
uint32_t ADC_Read(ADCInput_t ai) {
    ADC_TypeDef *ADC = ai.iface;

    ADC->CR |= ADC_CR_ADSTART;   // Start first ADC conversion, software triggered

    // Wait for conversion to complete.  Bounded wait: if the ADC is not
    // working, return 0 instead of freezing the whole main loop (which
    // also runs the touchpad scan and display updates).
    for (volatile int t = 0; t < 100000 && !(ADC->ISR & ADC_ISR_EOC); t++) {}

    return ADC->DR;  // Conversion result
}
