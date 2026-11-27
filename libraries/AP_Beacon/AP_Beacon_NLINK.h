/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once

#include "AP_Beacon.h"

#if AP_BEACON_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_Math/AP_Math.h>
#include <AP_HAL/AP_HAL.h>

#include "AP_Beacon_Backend.h"          // 不是 AP_Beacon.h

#if AP_BEACON_NLINK_ENABLED

class AP_Beacon_NLINK : public AP_Beacon_Backend
{
public:
    using AP_Beacon_Backend::AP_Beacon_Backend;   // 复用基类构造（开串口）

    bool healthy() override;
    void update() override;

private:
    void parse_byte(uint8_t b);
    void parse_frame();

    enum class ParseState : uint8_t { HEADER = 0, FUNC_MARK, PAYLOAD };

    ParseState _state = ParseState::HEADER;
    uint8_t  _header;
    uint8_t  _func_mark;
    uint16_t _frame_len;
    uint16_t _idx;
    uint8_t  _buf[128];
    uint32_t _last_update_ms;
};

#endif

#endif  // AP_BEACON_ENABLED
