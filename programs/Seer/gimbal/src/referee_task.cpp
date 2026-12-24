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

#include "referee_task.h"

bsp::UART* referee_uart = nullptr;
referee::Referee* referee_comm = nullptr;
referee::season::Protocol* referee_protocol = nullptr;
controller::RefereeRC* refereerc = nullptr;

void init_referee() {
    referee_uart = new bsp::UART(&BOARD_UART1);
    referee_uart->SetBaudrate(115200);
    referee_uart->SetupRx(300);
    referee_uart->SetupTx(300);

    referee_protocol = new referee::season::Protocol();
    referee_comm = new referee::Referee(referee_uart, *referee_protocol);

    // 裁判系统图传链路（VT13 遥控器接收），挂在 BOARD_UART2
    refereerc = new controller::RefereeRC(&BOARD_UART2);
}
