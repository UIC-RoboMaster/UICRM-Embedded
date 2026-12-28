/*###########################################################
 # Copyright (c) 2023-2024. BNU-HKBU UIC RoboMaster         #
 ###########################################################*/

#pragma once

#include "cmsis_os2.h"

extern osThreadId_t liftTaskHandle;

const osThreadAttr_t liftTaskAttribute =
    {.name = "liftTask",
     .attr_bits = osThreadDetached,
     .cb_mem = nullptr,
     .cb_size = 0,
     .stack_mem = nullptr,
     .stack_size = 512 * 4,
     .priority = (osPriority_t)osPriorityAboveNormal,
     .tz_module = 0,
     .reserved = 0};

void liftTask(void* arg);

