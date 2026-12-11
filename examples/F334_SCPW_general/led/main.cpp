#include "main.h"

#include "bsp_gpio.h"
#include "bsp_os.h"
#include "cmsis_os.h"
#include "tim.h"

void RM_RTOS_Init(void) {
    bsp::SetHighresClockTimer(&htim2);
}

void RM_RTOS_Default_Task(const void* args) {
    UNUSED(args);
    bsp::GPIO error_led(LED_ERR_GPIO_Port, LED_ERR_Pin);
    bsp::GPIO status_led(LED_STAT_GPIO_Port, LED_STAT_Pin);
    while (true) {
        error_led.Low();
        status_led.High();
        osDelay(500);
        error_led.High();
        status_led.Low();
        osDelay(500);
    }
}
