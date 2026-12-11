#include "main.h"

#include "bsp_os.h"
#include "buzzer.h"
#include "buzzer_songs.h"
#include "tim.h"

void RM_RTOS_Init(void) {
    bsp::SetHighresClockTimer(&htim2);
    driver::Buzzer buzzer(&htim1, 1, 1000000);
    buzzer.SingSong(driver::songs::Laohu);
}
