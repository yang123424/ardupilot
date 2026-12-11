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

#include "AP_Beacon_Backend.h"

#if AP_BEACON_NLINK_ENABLED

class AP_Beacon_NLINK : public AP_Beacon_Backend
{
public:
    using AP_Beacon_Backend::AP_Beacon_Backend;

    bool healthy() override;
    void update() override;

private:
    void parse_byte(uint8_t b);
    void parse_frame();

    // dual tag heading
    void update_tag_yaw(uint8_t tag_id, const Vector3f &pos_ned);
    void compute_and_send_yaw();

    struct TagSample {
        Vector3f pos_ned;       // beacon frame, before BCN_ORIENT_YAW is applied
        uint32_t last_ms {};
        bool valid {};
    };

    // [0] = position/range tag, [1] = heading tag
    TagSample _tags[2] {};

    float _yaw_filt {};            // filtered heading, radians
    bool _yaw_valid {};
    uint8_t _yaw_bad_count {};     // consecutive samples rejected by the innovation gate
    uint32_t _yaw_send_ms {};
    uint32_t _last_warn_ms {};

    // last position-tag sample, already corrected for BCN_ORIENT_YAW, used so the
    // visual odometry message carries a sane timestamp
    Vector3f _pos_ned {};
    float _pos_err {};
    uint32_t _pos_ms {};

    enum class ParseState : uint8_t {
        HEADER = 0,
        FUNC_MARK,
        PAYLOAD,
    };

    ParseState _state = ParseState::HEADER;
    uint16_t _frame_len = 0;
    uint16_t _idx = 0;
    uint8_t _buf[128];
    uint32_t _last_update_ms = 0;
};

#endif  // AP_BEACON_NLINK_ENABLED

#endif  // AP_BEACON_ENABLED
