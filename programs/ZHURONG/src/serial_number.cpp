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

#include "serial_number.h"

namespace zhurong {
    uint32_t SerialNumber(const uint32_t uid[3]) {
        uint32_t h = 0x811C9DC5U;
        for (const char b : "ZHURONG-SC") {
            if (b != '\0')
                h = (h ^ static_cast<uint8_t>(b)) * 0x01000193U;
        }
        for (unsigned word = 0; word < 3; ++word) {
            for (unsigned byte = 0; byte < 4; ++byte)
                h = (h ^ ((uid[word] >> (byte * 8)) & 0xFFU)) * 0x01000193U;
        }
        h ^= h >> 16;
        h *= 0x85EBCA6BU;
        h ^= h >> 13;
        h *= 0xC2B2AE35U;
        return h ^ (h >> 16);
    }
}  // namespace zhurong
