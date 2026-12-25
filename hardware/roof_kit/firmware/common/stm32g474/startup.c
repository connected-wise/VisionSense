/* SPDX-License-Identifier: Apache-2.0 */
/* Vector table and start code for the STM32G474. The interrupt numbers come from the CMSIS device header, so the table cannot be out of order. */
#include "rk_port.h"

extern uint32_t _stack_top, _data_load, _data_start, _data_end, _bss_start, _bss_end, _ccm_load, _ccm_start, _ccm_end;
int main(void);
void Reset_Handler(void);

__attribute__((weak)) void Default_Handler(void)
{
    /* An interrupt without a handler is a programming error. The crash record names it and the board starts again. */
    rk_crash(RK_CRASH_IRQ, __get_IPSR(), 0);
}

#define HANDLER(name) __attribute__((weak, alias("Default_Handler"))) void name(void)
HANDLER(SVC_Handler);
HANDLER(DebugMon_Handler);
HANDLER(PendSV_Handler);
HANDLER(WWDG_IRQHandler);
HANDLER(PVD_PVM_IRQHandler);
HANDLER(RTC_TAMP_LSECSS_IRQHandler);
HANDLER(RTC_WKUP_IRQHandler);
HANDLER(FLASH_IRQHandler);
HANDLER(RCC_IRQHandler);
HANDLER(EXTI0_IRQHandler);
HANDLER(EXTI1_IRQHandler);
HANDLER(EXTI2_IRQHandler);
HANDLER(EXTI3_IRQHandler);
HANDLER(EXTI4_IRQHandler);
HANDLER(DMA1_Channel1_IRQHandler);
HANDLER(DMA1_Channel2_IRQHandler);
HANDLER(DMA1_Channel3_IRQHandler);
HANDLER(DMA1_Channel4_IRQHandler);
HANDLER(DMA1_Channel5_IRQHandler);
HANDLER(DMA1_Channel6_IRQHandler);
HANDLER(DMA1_Channel7_IRQHandler);
HANDLER(ADC1_2_IRQHandler);
HANDLER(USB_HP_IRQHandler);
HANDLER(USB_LP_IRQHandler);
HANDLER(FDCAN1_IT0_IRQHandler);
HANDLER(FDCAN1_IT1_IRQHandler);
HANDLER(EXTI9_5_IRQHandler);
HANDLER(TIM1_BRK_TIM15_IRQHandler);
HANDLER(TIM1_UP_TIM16_IRQHandler);
HANDLER(TIM1_TRG_COM_TIM17_IRQHandler);
HANDLER(TIM1_CC_IRQHandler);
HANDLER(TIM2_IRQHandler);
HANDLER(TIM3_IRQHandler);
HANDLER(TIM4_IRQHandler);
HANDLER(I2C1_EV_IRQHandler);
HANDLER(I2C1_ER_IRQHandler);
HANDLER(I2C2_EV_IRQHandler);
HANDLER(I2C2_ER_IRQHandler);
HANDLER(SPI1_IRQHandler);
HANDLER(SPI2_IRQHandler);
HANDLER(USART1_IRQHandler);
HANDLER(USART2_IRQHandler);
HANDLER(USART3_IRQHandler);
HANDLER(EXTI15_10_IRQHandler);
HANDLER(RTC_Alarm_IRQHandler);
HANDLER(USBWakeUp_IRQHandler);
HANDLER(TIM8_BRK_IRQHandler);
HANDLER(TIM8_UP_IRQHandler);
HANDLER(TIM8_TRG_COM_IRQHandler);
HANDLER(TIM8_CC_IRQHandler);
HANDLER(ADC3_IRQHandler);
HANDLER(FMC_IRQHandler);
HANDLER(LPTIM1_IRQHandler);
HANDLER(TIM5_IRQHandler);
HANDLER(SPI3_IRQHandler);
HANDLER(UART4_IRQHandler);
HANDLER(UART5_IRQHandler);
HANDLER(TIM6_DAC_IRQHandler);
HANDLER(TIM7_DAC_IRQHandler);
HANDLER(DMA2_Channel1_IRQHandler);
HANDLER(DMA2_Channel2_IRQHandler);
HANDLER(DMA2_Channel3_IRQHandler);
HANDLER(DMA2_Channel4_IRQHandler);
HANDLER(DMA2_Channel5_IRQHandler);
HANDLER(ADC4_IRQHandler);
HANDLER(ADC5_IRQHandler);
HANDLER(UCPD1_IRQHandler);
HANDLER(COMP1_2_3_IRQHandler);
HANDLER(COMP4_5_6_IRQHandler);
HANDLER(COMP7_IRQHandler);
HANDLER(HRTIM1_Master_IRQHandler);
HANDLER(HRTIM1_TIMA_IRQHandler);
HANDLER(HRTIM1_TIMB_IRQHandler);
HANDLER(HRTIM1_TIMC_IRQHandler);
HANDLER(HRTIM1_TIMD_IRQHandler);
HANDLER(HRTIM1_TIME_IRQHandler);
HANDLER(HRTIM1_FLT_IRQHandler);
HANDLER(HRTIM1_TIMF_IRQHandler);
HANDLER(CRS_IRQHandler);
HANDLER(SAI1_IRQHandler);
HANDLER(TIM20_BRK_IRQHandler);
HANDLER(TIM20_UP_IRQHandler);
HANDLER(TIM20_TRG_COM_IRQHandler);
HANDLER(TIM20_CC_IRQHandler);
HANDLER(FPU_IRQHandler);
HANDLER(I2C4_EV_IRQHandler);
HANDLER(I2C4_ER_IRQHandler);
HANDLER(SPI4_IRQHandler);
HANDLER(FDCAN2_IT0_IRQHandler);
HANDLER(FDCAN2_IT1_IRQHandler);
HANDLER(FDCAN3_IT0_IRQHandler);
HANDLER(FDCAN3_IT1_IRQHandler);
HANDLER(RNG_IRQHandler);
HANDLER(LPUART1_IRQHandler);
HANDLER(I2C3_EV_IRQHandler);
HANDLER(I2C3_ER_IRQHandler);
HANDLER(DMAMUX_OVR_IRQHandler);
HANDLER(QUADSPI_IRQHandler);
HANDLER(DMA1_Channel8_IRQHandler);
HANDLER(DMA2_Channel6_IRQHandler);
HANDLER(DMA2_Channel7_IRQHandler);
HANDLER(DMA2_Channel8_IRQHandler);
HANDLER(CORDIC_IRQHandler);
HANDLER(FMAC_IRQHandler);

#define V(name) [16 + name##_IRQn] = name##_IRQHandler
__attribute__((section(".isr_vector"), used)) static void (*const vectors[16 + 102])(void) = {
    [0] = (void (*)(void))(uintptr_t)&_stack_top,
    [1] = Reset_Handler,
    [2] = NMI_Handler,
    [3] = HardFault_Handler,
    [4] = HardFault_Handler, /* memory management */
    [5] = HardFault_Handler, /* bus */
    [6] = HardFault_Handler, /* usage */
    [11] = SVC_Handler,
    [12] = DebugMon_Handler,
    [14] = PendSV_Handler,
    [15] = SysTick_Handler,
    V(WWDG),
    V(PVD_PVM),
    V(RTC_TAMP_LSECSS),
    V(RTC_WKUP),
    V(FLASH),
    V(RCC),
    V(EXTI0),
    V(EXTI1),
    V(EXTI2),
    V(EXTI3),
    V(EXTI4),
    V(DMA1_Channel1),
    V(DMA1_Channel2),
    V(DMA1_Channel3),
    V(DMA1_Channel4),
    V(DMA1_Channel5),
    V(DMA1_Channel6),
    V(DMA1_Channel7),
    V(ADC1_2),
    V(USB_HP),
    V(USB_LP),
    V(FDCAN1_IT0),
    V(FDCAN1_IT1),
    V(EXTI9_5),
    V(TIM1_BRK_TIM15),
    V(TIM1_UP_TIM16),
    V(TIM1_TRG_COM_TIM17),
    V(TIM1_CC),
    V(TIM2),
    V(TIM3),
    V(TIM4),
    V(I2C1_EV),
    V(I2C1_ER),
    V(I2C2_EV),
    V(I2C2_ER),
    V(SPI1),
    V(SPI2),
    V(USART1),
    V(USART2),
    V(USART3),
    V(EXTI15_10),
    V(RTC_Alarm),
    V(USBWakeUp),
    V(TIM8_BRK),
    V(TIM8_UP),
    V(TIM8_TRG_COM),
    V(TIM8_CC),
    V(ADC3),
    V(FMC),
    V(LPTIM1),
    V(TIM5),
    V(SPI3),
    V(UART4),
    V(UART5),
    V(TIM6_DAC),
    V(TIM7_DAC),
    V(DMA2_Channel1),
    V(DMA2_Channel2),
    V(DMA2_Channel3),
    V(DMA2_Channel4),
    V(DMA2_Channel5),
    V(ADC4),
    V(ADC5),
    V(UCPD1),
    V(COMP1_2_3),
    V(COMP4_5_6),
    V(COMP7),
    V(HRTIM1_Master),
    V(HRTIM1_TIMA),
    V(HRTIM1_TIMB),
    V(HRTIM1_TIMC),
    V(HRTIM1_TIMD),
    V(HRTIM1_TIME),
    V(HRTIM1_FLT),
    V(HRTIM1_TIMF),
    V(CRS),
    V(SAI1),
    V(TIM20_BRK),
    V(TIM20_UP),
    V(TIM20_TRG_COM),
    V(TIM20_CC),
    V(FPU),
    V(I2C4_EV),
    V(I2C4_ER),
    V(SPI4),
    V(FDCAN2_IT0),
    V(FDCAN2_IT1),
    V(FDCAN3_IT0),
    V(FDCAN3_IT1),
    V(RNG),
    V(LPUART1),
    V(I2C3_EV),
    V(I2C3_ER),
    V(DMAMUX_OVR),
    V(QUADSPI),
    V(DMA1_Channel8),
    V(DMA2_Channel6),
    V(DMA2_Channel7),
    V(DMA2_Channel8),
    V(CORDIC),
    V(FMAC),
};

void Reset_Handler(void)
{
    /* The floating point unit first, because the compiler may use its registers anywhere. */
    SCB->CPACR |= (3uL << 20) | (3uL << 22);
    __DSB();
    __ISB();
    SCB->VTOR = (uint32_t)(uintptr_t)vectors;
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk;
    SCB->CCR |= SCB_CCR_DIV_0_TRP_Msk;
    for (uint32_t *d = &_data_start, *s = &_data_load; d != &_data_end;)
        *d++ = *s++;
    for (uint32_t *d = &_ccm_start, *s = &_ccm_load; d != &_ccm_end;)
        *d++ = *s++;
    for (uint32_t *d = &_bss_start; d != &_bss_end;)
        *d++ = 0;
    (void)main();
    rk_crash(RK_CRASH_MAIN_ENDED, 0, 0);
}
