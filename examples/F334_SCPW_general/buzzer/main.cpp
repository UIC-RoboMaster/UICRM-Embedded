#include "main.h"

#include "bsp_os.h"
#include "buzzer.h"
#include "buzzer_songs.h"
#include "tim.h"

void RM_RTOS_Init(void) {
    bsp::SetHighresClockTimer(&htim2);
    // 3% duty lowers the volume: the fundamental amplitude is sin(pi * 0.03) ~= 1/10 of 50% duty
    driver::Buzzer buzzer(&htim1, 1, 1000000, 3);
    buzzer.SingSong(driver::songs::Laohu);
}
