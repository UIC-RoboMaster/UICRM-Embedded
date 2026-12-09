/*###########################################################
 # Copyright (c) 2023-2024. BNU-HKBU UIC RoboMaster         #
 #                                                          #
 # This program is free software: you can redistribute it   #
 # and/or modify it under the terms of the GNU General      #
 # Public License as published by the Free Software         #
 # Foundation, either version 3 of the License, or (at      #
 # your option) any later version.                          #
 #                                                          #
 # This program is distributed in the hope that it will be  #
 # useful, but WITHOUT ANY WARRANTY; without even           #
 # the implied warranty of MERCHANTABILITY or FITNESS       #
 # FOR A PARTICULAR PURPOSE.  See the GNU General           #
 # Public License for more details.                         #
 #                                                          #
 # You should have received a copy of the GNU General       #
 # Public License along with this program.  If not, see     #
 # <https://www.gnu.org/licenses/>.                         #
 ###########################################################*/

#include "imu_task.h"
#include "public_port.h"

osThreadId_t imuTaskHandle;

imu::DMIMU* dm_imu = nullptr;

void imuTask(void* arg) {
    UNUSED(arg);

    osDelay(500);  // Allow the external module to boot.
    while (!dm_imu->SetActiveMode(false))
        osDelay(10);
    osDelay(10);
    while (true) {
        // CAN RX updates the attitude; retry on the next cycle if TX is busy.
        dm_imu->getEuler();
        osDelay(2);
    }
}

void init_imu() {
    imu::DMIMU_init_t imu_init = {};
    imu_init.can = can2;
    imu_init.tx_id = 0x01;
    imu_init.rx_id = 0x11;
    dm_imu = new imu::DMIMU(imu_init);
}