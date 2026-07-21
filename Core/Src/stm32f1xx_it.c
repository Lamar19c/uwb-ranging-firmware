#include "main.h"
#include "stm32f1xx_it.h"
#include "../shared/shared_config.h"

extern volatile bool uwb_irq_pending;

void NMI_Handler(void) { while(1); }
void HardFault_Handler(void) {
    /* Toggle all LEDs rapidly to indicate fault */
    while(1) {
        HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_11);
        for (volatile uint32_t i = 0; i < 1000000; i++);
    }
}
void MemManage_Handler(void) { while(1); }
void BusFault_Handler(void) { while(1); }
void UsageFault_Handler(void) { while(1); }
void SVC_Handler(void) {}
void DebugMon_Handler(void) {}
void PendSV_Handler(void) {}

void SysTick_Handler(void) {
    HAL_IncTick();
}

void EXTI0_IRQHandler(void) {
    HAL_GPIO_EXTI_IRQHandler(DWM_IRQ_Pin);
}
