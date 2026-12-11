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

#include <GCS_MAVLink/GCS.h>
#include <AP_VisualOdom/AP_VisualOdom.h>

// NLink protocol
#define NLINK_FRAME_HEADER      0x55    // frame header of all NLink frames
#define NLINK_FUNC_MARK_TAG0    0x01    // function mark of the tag position frame
#define NLINK_TAG0_FRAME_LEN    128     // length of the tag position frame
#define NLINK_TAG0_POS_OFS      4       // offset of x, y and z (int24, little-endian, mm)
#define NLINK_TAG0_DIST_OFS     22      // offset of the distance to anchor 0 (int24, little-endian, mm)
#define NLINK_TAG0_NUM_DIST     8       // number of anchor distances in the frame
#define NLINK_TAG0_EOP_OFS      117     // offset of the x, y and z position error (uint8, cm)
#define NLINK_MAX_BYTES_READ    1024    // max number of bytes processed per update call

#define NLINK_TAG0_ID_OFS       2       // id of the node that sent the frame
#define NLINK_TAG0_ROLE_OFS     3       // role of the node (2 = tag)
#define NLINK_ROLE_TAG          2       // role value of a tag

#define NLINK_TAG_TIMEOUT_MS    100     // a tag sample older than this is not used
#define NLINK_TAG_SYNC_MS       20      // max age difference between the two tag samples
#define NLINK_TAG_YAW_ALPHA     0.25f   // first order low pass gain per update
#define NLINK_TAG_YAW_SEND_MS   20      // EKF allows external nav at 50Hz
#define NLINK_TAG_YAW_REJECT_MAX 5      // consecutive 20deg innovations before re-initialising
#define NLINK_TAG_MIN_BASELINE  0.10f   // reject degenerate baselines (m)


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

    // only tag frames carry a position
    if (_buf[NLINK_TAG0_ROLE_OFS] != NLINK_ROLE_TAG) {
        return;
    }
    const uint8_t tag_id = _buf[NLINK_TAG0_ID_OFS];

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

    const bool two_tag = tag_yaw_enabled() && (get_tag_yaw_id() != get_tag_pos_id());

    // position and ranges only come from the tag selected by BCN_TAG_POS_ID,
    // otherwise the EKF would see the vehicle jumping between the two tags and
    // the ranges would not match the reported position
    if (tag_id == get_tag_pos_id()) {
        set_vehicle_position(pos_ned_m, pos_err_m);

        // remember the sample for the visual odometry message, corrected for
        // BCN_ORIENT_YAW exactly like the frontend position
        _pos_ned = correct_for_orient_yaw(pos_ned_m);
        _pos_err = pos_err_m;
        _pos_ms = AP_HAL::millis();
        _last_update_ms = _pos_ms;

        // the beacon positions come from the A1_POS .. A4_POS parameters
        const uint8_t num_anchors = update_beacon_positions_from_params();
        const uint8_t num_dist = MIN((uint8_t)NLINK_TAG0_NUM_DIST, num_anchors);
        for (uint8_t i = 0; i < num_dist; i++) {
            const float dist_m = read_i24_le(&_buf[NLINK_TAG0_DIST_OFS + i * 3]) * 0.001f;
            if (!is_positive(dist_m)) {
                continue;
            }
            set_beacon_distance(i, dist_m);
        }
    }

    if (two_tag) {
        update_tag_yaw(tag_id, pos_ned_m);
    }
}

bool AP_Beacon_NLINK::healthy()
{
    // no serial port configured or no frame received yet
    if (uart == nullptr || _last_update_ms == 0) {
        return false;
    }

    return (AP_HAL::millis() - _last_update_ms) < AP_BEACON_TIMEOUT_MS;
}

// store a tag sample and, once both tags are fresh, calculate the heading
void AP_Beacon_NLINK::update_tag_yaw(uint8_t tag_id, const Vector3f &pos_ned)
{
    uint8_t slot;
    if (tag_id == get_tag_pos_id()) {
        slot = 0;
    } else if (tag_id == get_tag_yaw_id()) {
        slot = 1;
    } else {
        return;     // tag we are not interested in
    }

    _tags[slot].pos_ned = pos_ned;
    _tags[slot].last_ms = AP_HAL::millis();
    _tags[slot].valid = true;

    // the heading needs the position tag as well, it is calculated when the
    // second of the two samples arrives
    compute_and_send_yaw();
}

void AP_Beacon_NLINK::compute_and_send_yaw()
{
    const uint32_t now_ms = AP_HAL::millis();

    // both samples must be recent and close together, otherwise rotation
    // between the two frames corrupts the heading
    if (!_tags[0].valid || !_tags[1].valid) {
        return;
    }
    if (now_ms - _tags[0].last_ms > NLINK_TAG_TIMEOUT_MS ||
        now_ms - _tags[1].last_ms > NLINK_TAG_TIMEOUT_MS) {
        _yaw_valid = false;     // do not keep sending a stale heading
        _yaw_bad_count = 0;
        return;
    }
    const uint32_t dt = (_tags[0].last_ms > _tags[1].last_ms) ?
                        (_tags[0].last_ms - _tags[1].last_ms) :
                        (_tags[1].last_ms - _tags[0].last_ms);
    if (dt > NLINK_TAG_SYNC_MS) {
        if (now_ms - _last_warn_ms > 5000) {
            _last_warn_ms = now_ms;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "NLink: tag sync %ums", (unsigned)dt);
        }
        return;
    }

    // baseline in the beacon frame, corrected for BCN_ORIENT_YAW exactly like a position
    const Vector3f d = correct_for_orient_yaw(_tags[1].pos_ned - _tags[0].pos_ned);
    const float baseline = d.xy().length();
    if (baseline < NLINK_TAG_MIN_BASELINE) {
        return;
    }

    // reject a bad pairing: swapped ids, one tag not rigidly mounted, or a lost tag
    const float sep = get_tag_sep_m();
    if ((sep > 0.1f) && ((baseline < 0.75f * sep) || (baseline > 1.25f * sep))) {
        if (now_ms - _last_warn_ms > 5000) {
            _last_warn_ms = now_ms;
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "NLink: tag spacing %.2fm", (double)baseline);
        }
        return;
    }

    // heading of the baseline, corrected for the mounting angle
    // (BCN_TAG_YAW_OFS is in degrees, the accessor returns radians)
    const float yaw_rad = wrap_PI(atan2f(d.y, d.x) - get_tag_yaw_offset_rad());

    // first order low pass with an innovation gate for multipath jumps
    if (!_yaw_valid) {
        _yaw_filt = yaw_rad;
        _yaw_valid = true;
        _yaw_bad_count = 0;
    } else {
        const float err = wrap_PI(yaw_rad - _yaw_filt);
        if (fabsf(err) > radians(20.0f)) {
            // reject isolated jumps, but do not lock the filter out forever if
            // the heading really changed (e.g. the vehicle was spun by hand)
            if (++_yaw_bad_count < NLINK_TAG_YAW_REJECT_MAX) {
                return;
            }
            _yaw_filt = yaw_rad;
            _yaw_bad_count = 0;
        } else {
            _yaw_bad_count = 0;
            _yaw_filt = wrap_PI(_yaw_filt + err * NLINK_TAG_YAW_ALPHA);
        }
    }

    // the EKF limits external navigation data to 50Hz
    if (now_ms - _yaw_send_ms < NLINK_TAG_YAW_SEND_MS) {
        return;
    }
    _yaw_send_ms = now_ms;

#if HAL_VISUALODOM_ENABLED
    AP_VisualOdom *vo = AP::visualodom();
    if (vo == nullptr) {
        return;
    }

    // angular error of the heading estimate: sqrt(2) * position noise / baseline.
    // the EKF will clamp this to a minimum of 5 degrees anyway
    const float ang_err = constrain_float(1.4142f * MAX(_pos_err, 0.05f) / baseline,
                                          radians(5.0f), radians(30.0f));

    Quaternion attitude;
    attitude.from_euler(0.0f, 0.0f, _yaw_filt);

    // both position and yaw are referenced to the position-tag sample time, so
    // the EKF does not fuse a stale position as if it was fresh
    vo->handle_pose_estimate(AP_HAL::micros64(), _pos_ms,
                             _pos_ned.x, _pos_ned.y, _pos_ned.z, attitude,
                             _pos_err, ang_err, 0, 0);
#endif  // HAL_VISUALODOM_ENABLED
}

#endif  // AP_BEACON_ENABLED
