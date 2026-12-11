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

#include "buzzer.h"

namespace driver {

    Buzzer::Buzzer(TIM_HandleTypeDef* htim, uint32_t channel, uint32_t clock_freq, uint32_t duty_percent)
        : pwm_(htim, channel, clock_freq, 0, 0) {
        if (duty_percent < 1)
            duty_percent = 1;
        if (duty_percent > 50)
            duty_percent = 50;
        duty_percent_ = duty_percent;
        pwm_.Start();
    }

    void Buzzer::SingTone(const BuzzerNote& note) {
        if (note == BuzzerNote::Silent) {
            Off();
            return;
        }
        if (note != BuzzerNote::Finish) {
            pwm_.SetFrequency(static_cast<uint32_t>(note));
            pwm_.SetPulseWidth(1000000 / static_cast<uint32_t>(note) * duty_percent_ / 100);
        }
    }

    void Buzzer::SingSong(const BuzzerNoteDelayed* delayed_notes, buzzer_delay_t delay_func) {
        while (delayed_notes->note != BuzzerNote::Finish) {
            SingTone(delayed_notes->note);
            delay_func(delayed_notes->delay);
            ++delayed_notes;
        }
        Off();
    }

    void Buzzer::Off() {
        pwm_.SetPulseWidth(0);
    }

}  // namespace driver
