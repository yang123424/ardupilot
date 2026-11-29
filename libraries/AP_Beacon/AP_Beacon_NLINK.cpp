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

#include "AP_Beacon_NLINK.h"

#if AP_BEACON_ENABLED

// NLink protocol
#define NLINK_FRAME_HEADER      0x55    // frame header of all NLink frames
#define NLINK_FUNC_MARK_TAG0    0x01    // function mark of the tag position frame
#define NLINK_TAG0_FRAME_LEN    128     // length of the tag position frame
#define NLINK_TAG0_POS_OFS      4       // offset of x, y and z (int24, little-endian, mm)
#define NLINK_TAG0_DIST_OFS     22      // offset of the distance to anchor 0 (int24, little-endian, mm)
#define NLINK_TAG0_NUM_DIST     8       // number of anchor distances in the frame
#define NLINK_TAG0_EOP_OFS      117     // offset of the x, y and z position error (uint8, cm)
#define NLINK_MAX_BYTES_READ    1024    // max number of bytes processed per update call

static int32_t read_i24_le(const uint8_t *p)
{
    return ((int32_t)p[2] << 24 | (int32_t)p[1] << 16 | (int32_t)p[0] << 8) >> 8;
}

void AP_Beacon_NLINK::update()
{
    if (uart == nullptr) {
        return;
    }

    // limit the number of bytes processed per call to keep the main loop responsive
    uint32_t nbytes = MIN(uart->available(), (uint32_t)NLINK_MAX_BYTES_READ);
    while (nbytes-- > 0) {
        const int16_t b = uart->read();
        if (b < 0) {
            break;
        }
        parse_byte((uint8_t)b);
    }
}

void AP_Beacon_NLINK::parse_byte(uint8_t b)
{
    switch (_state) {
    case ParseState::HEADER:
        if (b == NLINK_FRAME_HEADER) {
            _idx = 0;
            _buf[_idx++] = b;
            _state = ParseState::FUNC_MARK;
        }
        break;

    case ParseState::FUNC_MARK:
        if (b == NLINK_FUNC_MARK_TAG0) {
            _buf[_idx++] = b;
            _frame_len = NLINK_TAG0_FRAME_LEN;
            _state = ParseState::PAYLOAD;
        } else {
            // unknown frame, start looking for a header again
            _state = ParseState::HEADER;
        }
        break;

    case ParseState::PAYLOAD:
        _buf[_idx++] = b;
        if (_idx >= _frame_len) {
            parse_frame();
            _state = ParseState::HEADER;
        }
        break;
    }
}

void AP_Beacon_NLINK::parse_frame()
{
    static_assert(NLINK_TAG0_FRAME_LEN <= sizeof(_buf), "frame does not fit in the receive buffer");

    // the last byte of the frame is the sum of all the preceding bytes
    uint8_t sum = 0;
    for (uint16_t i = 0; i < _frame_len - 1; i++) {
        sum += _buf[i];
    }
    if (sum != _buf[_frame_len - 1]) {
        return;
    }

    // the tag position is reported in mm in a local ENU frame
    const Vector3f pos_enu_m {
        read_i24_le(&_buf[NLINK_TAG0_POS_OFS]) * 0.001f,
        read_i24_le(&_buf[NLINK_TAG0_POS_OFS + 3]) * 0.001f,
        read_i24_le(&_buf[NLINK_TAG0_POS_OFS + 6]) * 0.001f
    };

    // convert to the NED frame used by the backend
    const Vector3f pos_ned_m { pos_enu_m.y, pos_enu_m.x, -pos_enu_m.z };

    // the position error is reported in cm for the x and y axes
    const float pos_err_m = MAX(0.1f, Vector2f(_buf[NLINK_TAG0_EOP_OFS],
                                               _buf[NLINK_TAG0_EOP_OFS + 1]).length() * 0.01f);

    set_vehicle_position(pos_ned_m, pos_err_m);

    // the distance from the tag to each anchor is reported in mm, dis0 .. dis3
    // correspond to the anchors configured in A1_POS .. A4_POS
    const uint8_t num_dist = MIN((uint8_t)NLINK_TAG0_NUM_DIST, (uint8_t)AP_BEACON_MAX_BEACONS);
    for (uint8_t i = 0; i < num_dist; i++) {
        const float dist_m = read_i24_le(&_buf[NLINK_TAG0_DIST_OFS + i * 3]) * 0.001f;
        if (!is_positive(dist_m)) {
            // this anchor is not in range, don't report a distance for it
            continue;
        }
        set_beacon_distance(i, dist_m);
    }

    // the beacon positions come from the A1_POS .. A4_POS parameters
    update_beacon_positions_from_params();

    _last_update_ms = AP_HAL::millis();
}

bool AP_Beacon_NLINK::healthy()
{
    // no serial port configured or no frame received yet
    if (uart == nullptr || _last_update_ms == 0) {
        return false;
    }

    return (AP_HAL::millis() - _last_update_ms) < AP_BEACON_TIMEOUT_MS;
}

#endif  // AP_BEACON_ENABLED
