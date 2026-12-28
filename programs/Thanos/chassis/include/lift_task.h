/*###########################################################
 # Copyright (c) 2023-2024. BNU-HKBU UIC RoboMaster         #
 ###########################################################*/

#pragma once

#include "DjiMotorBase.h"
#include "can_bridge.h"
#include "cmsis_os2.h"

extern driver::DjiMotorBase* LeftLift_motor;
extern driver::DjiMotorBase* RightLift_motor;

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

void update_lift_command(
    communication::can_bridge_ext_id_t ext_id, communication::can_bridge_data_t data, void* args
);
void liftTask(void* arg);
