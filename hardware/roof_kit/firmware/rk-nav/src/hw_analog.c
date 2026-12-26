/* SPDX-License-Identifier: Apache-2.0 */
/* ADC1 for the input voltage and the chip, I2C1 for the TMP102. Both are polled from the main loop and give up after a limit. */
#include "hw.h"
#include "rk_chip_temp.h"
#include "rk_nav_pins.h"
#include "rk_port.h"

/* Inner channels of ADC1, from stm32g4xx_ll_adc.h of the maker. */
#define CHANNEL_CHIP 16u
#define CHANNEL_REFERENCE 18u
#define CAL_REFERENCE (*(const volatile uint16_t *)RK_CAL_VREF_ADDR)
#define CAL_30 (*(const volatile uint16_t *)RK_CAL_TEMP30_ADDR)
#define CAL_130 (*(const volatile uint16_t *)RK_CAL_TEMP130_ADDR)
#define LIMIT_US 200u

static bool wait_adc(volatile const uint32_t *reg, uint32_t mask, uint32_t value)
{
    const uint32_t start = rk_micros();
    while ((*reg & mask) != value) {
        if (rk_micros() - start > LIMIT_US)
            return false;
    }
    return true;
}

bool hw_analog_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_ADC12EN;
    (void)RCC->AHB2ENR;
    ADC12_COMMON->CCR = 3u << ADC_CCR_CKMODE_Pos | ADC_CCR_VREFEN | ADC_CCR_VSENSESEL; /* 170 MHz / 4 */
    ADC1->CR = 0;                /* leaves deep power down */
    ADC1->CR = ADC_CR_ADVREGEN;
    rk_delay_us(20);
    ADC1->CR |= ADC_CR_ADCAL;
    if (!wait_adc(&ADC1->CR, ADC_CR_ADCAL, 0))
        return false;
    rk_delay_us(1);
    ADC1->SMPR2 = 7u << ADC_SMPR2_SMP15_Pos | 7u << ADC_SMPR2_SMP16_Pos | 7u << ADC_SMPR2_SMP18_Pos; /* 640 clocks, 15 us */
    ADC1->CFGR = ADC_CFGR_JQDIS | ADC_CFGR_OVRMOD;
    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADEN;
    return wait_adc(&ADC1->ISR, ADC_ISR_ADRDY, ADC_ISR_ADRDY);
}

static bool convert(uint32_t channel, uint16_t *out)
{
    uint32_t sum = 0;
    ADC1->SQR1 = channel << ADC_SQR1_SQ1_Pos;
    for (unsigned i = 0; i < 4u; i++) {
        ADC1->ISR = ADC_ISR_EOC;
        ADC1->CR |= ADC_CR_ADSTART;
        if (!wait_adc(&ADC1->ISR, ADC_ISR_EOC, ADC_ISR_EOC))
            return false;
        sum += ADC1->DR;
    }
    *out = (uint16_t)(sum / 4u);
    return true;
}

bool hw_analog_read(hw_analog_t *a)
{
    a->cal_reference = CAL_REFERENCE;
    a->cal30 = CAL_30;
    a->cal130 = CAL_130;
    return convert(RK_VIN_SENSE_ADC1_CH, &a->input) && convert(CHANNEL_REFERENCE, &a->reference) && convert(CHANNEL_CHIP, &a->chip);
}

/* ------------------------------------------------------------------ I2C1, 100 kHz */
void hw_i2c_init(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_I2C1EN;
    (void)RCC->APB1ENR1;
    I2C1->CR1 = 0;
    /* Steps of 16 / 170 MHz = 94 ns: low 5.0 us, high 4.1 us, data setup 470 ns, data hold 190 ns. */
    I2C1->TIMINGR = 15u << I2C_TIMINGR_PRESC_Pos | 4u << I2C_TIMINGR_SCLDEL_Pos | 2u << I2C_TIMINGR_SDADEL_Pos | 42u << I2C_TIMINGR_SCLH_Pos | 52u << I2C_TIMINGR_SCLL_Pos;
    I2C1->CR1 = I2C_CR1_PE;
}

static bool wait_i2c(uint32_t flag)
{
    const uint32_t start = rk_micros();
    while ((I2C1->ISR & flag) == 0u) {
        if ((I2C1->ISR & (I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO)) != 0u || rk_micros() - start > 1000u)
            return false;
    }
    return true;
}

bool hw_i2c_read_register(uint8_t address, uint8_t reg, uint8_t *data, size_t len)
{
    I2C1->CR2 = (uint32_t)address << 1 | 1u << I2C_CR2_NBYTES_Pos | I2C_CR2_START;
    bool ok = wait_i2c(I2C_ISR_TXIS);
    if (ok)
        I2C1->TXDR = reg;
    ok = ok && wait_i2c(I2C_ISR_TC);
    if (ok)
        I2C1->CR2 = (uint32_t)address << 1 | (uint32_t)len << I2C_CR2_NBYTES_Pos | I2C_CR2_RD_WRN | I2C_CR2_AUTOEND | I2C_CR2_START;
    for (size_t i = 0; i < len && ok; i++) {
        ok = wait_i2c(I2C_ISR_RXNE);
        data[i] = (uint8_t)I2C1->RXDR;
    }
    ok = ok && wait_i2c(I2C_ISR_STOPF);
    if (!ok) { /* start again from a clean state next time */
        I2C1->CR1 = 0;
        (void)I2C1->CR1;
        rk_delay_us(1);
        I2C1->CR1 = I2C_CR1_PE;
    }
    I2C1->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF;
    return ok;
}
