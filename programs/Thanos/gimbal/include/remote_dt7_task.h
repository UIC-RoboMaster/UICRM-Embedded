/*###########################################################
 # Copyright (c) 2026-2027. BNBU/UIC RoboMaster             #
 #                                                          #
 # This program is free software: you can redistribute it   #
 # and/or modify it under the terms of the GNU General      #
 # Public License as published by the Free Software         #
 # Foundation, either version 3 of the License, or (at      #
 # your option) any later version.                          #
 #                                                          #
 # This program is distributed in the hope that it will be  #
 # useful, but WITHOUT ANY WARRANTY; without even the       #
 # implied warranty of MERCHANTABILITY or FITNESS FOR A     #
 # PARTICULAR PURPOSE.  See the GNU General Public License  #
 # for more details.                                        #
 #                                                          #
 # You should have received a copy of the GNU General       #
 # Public License along with this program.  If not, see     #
 # <https://www.gnu.org/licenses/>.                         #
 ###########################################################*/

#pragma once

#include "dbus.h"
#include "remote_task.h"

// DT7 映射：右摇杆平移，左摇杆云台 pitch/yaw；
// 右拨杆上拨切换锁止（开/关交替）、下档急停；左拨杆上档切摩擦轮、下档拨弹；
// SHIFT 切模式、Z 切摩擦轮、F 切热量绕过、鼠标左键拨弹。
// 右拨杆原有的模式切换逻辑保留在 remote_dt7_task.cpp 中但暂未启用。
extern controller::DBUS* dt7;

// 读取 DT7 接收器；返回 false 表示输入不可用。
bool read_dt7(controller::DbusFrame& state);
