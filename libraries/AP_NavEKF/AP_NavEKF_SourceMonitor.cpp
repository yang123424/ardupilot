#include "AP_NavEKF_SourceMonitor.h"

#include <AP_Math/AP_Math.h>
#include <cmath>

namespace {

// minimum time between two automatic source set switches (ms)
constexpr uint32_t DWELL_MS = 5000;

// suppress automatic switching for this long after a pilot change (ms)
constexpr uint32_t MANUAL_HOLD_MS = 10000;

// number of 10Hz update calls needed before a switch is made
constexpr int16_t VOTES_MAX = 20;

// absolute velocity innovation limits in m/s
constexpr float GPS_INNOV_MAX = 2.0f;
constexpr float EXTNAV_INNOV_MAX = 0.5f;

// HDOP limits used when the receiver reports no horizontal accuracy
constexpr float HDOP_GOOD = 2.0f;
constexpr float HDOP_BAD = 4.0f;

// a GPS that claims good accuracy but fails the innovation checks is not used
// again for at least this long, doubling on every repeat
constexpr uint32_t QUARANTINE_MIN_MS = 30000;
constexpr uint32_t QUARANTINE_MAX_MS = 300000;

bool innovation_ok(const SourceQualitySample &s, float sigma_bad, float innov_max)
{
    if (!s.innov_available) {
        return false;
    }
    return (s.innov_sigma <= sigma_bad) && (s.innov_max <= innov_max);
}

}  // namespace

// evaluate the GPS source quality
SourceQuality AP_NavEKF_SourceMonitor::evaluate_gps(const SourceQualitySample &s, const Thresholds &thr, uint32_t now_ms)
{
    SourceQuality q {};
    q.sacc = s.have_sacc ? s.sacc : -1.0f;
    q.hacc = s.have_hacc ? s.hacc : -1.0f;
    q.sats = s.sats;

    // hard gate: valid 3D fix, fresh data and enough satellites
    if (!s.valid_position || !s.fresh || (s.sats < thr.sats_min)) {
        return q;
    }
    q.base = true;

    // velocity accuracy, skipped when the receiver does not report sAcc
    bool vel_ok = true;
    bool vel_usable = true;
    if (s.have_sacc) {
        vel_ok = s.sacc <= thr.sacc_good;
        vel_usable = s.sacc <= thr.sacc_bad;
    }

    // position accuracy, falling back to HDOP when the receiver has no hAcc
    bool pos_ok = true;
    bool pos_usable = true;
    if (s.have_hacc) {
        pos_ok = s.hacc <= thr.hacc_good;
        pos_usable = s.hacc <= thr.hacc_bad;
    } else if (s.have_hdop) {
        pos_ok = s.hdop <= HDOP_GOOD;
        pos_usable = s.hdop <= HDOP_BAD;
    }

    // EKF innovation consistency. Innovations are only available while the EKF
    // is processing GPS data, which happens for the active source set and, when
    // all velocities are fused, for every configured set
    bool innov_ok;
    bool innov_bad = false;
    if (s.innov_available) {
        innov_ok = innovation_ok(s, thr.sigma_bad, GPS_INNOV_MAX);
        innov_bad = !innov_ok;
    } else {
        // nothing to check: only a problem when we are meant to be using GPS
        innov_ok = !s.active;
    }

    // a GPS that reports good accuracy but fails the innovations is quarantined
    if (innov_bad && s.active) {
        if (!_quarantined) {
            _quarantined = true;
            _quarantine_ms = now_ms;
            if (_quarantine_count < 255) {
                _quarantine_count++;
            }
        }
    } else if (innov_ok && s.active) {
        // confirmed healthy while in use, clear the quarantine
        _quarantined = false;
        _quarantine_count = 0;
    }

    q.usable = vel_usable && pos_usable && innov_ok;
    q.good = q.usable && vel_ok && pos_ok && !quarantined(now_ms);
    return q;
}

// evaluate the ExternalNav source quality
SourceQuality AP_NavEKF_SourceMonitor::evaluate_extnav(const SourceQualitySample &s, const Thresholds &thr)
{
    SourceQuality q {};
    q.sacc = -1.0f;
    q.hacc = -1.0f;

    if (s.innov_available) {
        q.base = true;
        q.usable = innovation_ok(s, thr.sigma_bad, EXTNAV_INNOV_MAX);
    } else {
        // no innovations: the EKF is not fusing this source at the moment. Fall
        // back to the device health so the source can still be switched to
        q.base = s.present;
        q.usable = s.present;
    }
    q.good = q.usable;
    return q;
}

// run the decision state machine
int8_t AP_NavEKF_SourceMonitor::update(uint8_t active_set, uint8_t gps_set, uint8_t extnav_set,
                                       const SourceQuality &gps, const SourceQuality &extnav,
                                       uint32_t now_ms)
{
    // only act when one of the monitored sets is active
    if ((active_set != gps_set) && (active_set != extnav_set)) {
        return -1;
    }

    // do not fight a recent pilot change
    if ((_manual_ms != 0) && ((now_ms - _manual_ms) < MANUAL_HOLD_MS)) {
        return -1;
    }

    // vote: negative prefers the GPS set, positive the external nav set
    if (gps.good) {
        _vote = MAX(_vote - 1, -VOTES_MAX);
    } else if ((!extnav.usable) && gps.base) {
        // external nav cannot be trusted: stay on, or fall back to, GPS even
        // when the GPS accuracy is poor
        _vote = MAX(_vote - 1, -VOTES_MAX);
    } else if ((!gps.usable) && extnav.usable) {
        _vote = MIN(_vote + 1, VOTES_MAX);
    }

    int8_t target = -1;
    if (_vote <= -VOTES_MAX) {
        target = gps_set;
    } else if (_vote >= VOTES_MAX) {
        target = extnav_set;
    }
    if ((target < 0) || (target == (int8_t)active_set)) {
        return -1;
    }

    // limit the switch rate
    if ((_last_switch_ms != 0) && ((now_ms - _last_switch_ms) < DWELL_MS)) {
        return -1;
    }

    // only switch to a source that is at least usable, or back to GPS when the
    // external nav has become untrustworthy
    bool allow;
    if (target == (int8_t)extnav_set) {
        allow = extnav.usable;
    } else {
        allow = gps.usable || ((!extnav.usable) && gps.base);
    }
    if (!allow) {
        return -1;
    }

    _vote = 0;
    _last_switch_ms = now_ms;
    return target;
}

// true while the GPS is in the quarantine window
bool AP_NavEKF_SourceMonitor::quarantined(uint32_t now_ms)
{
    if (!_quarantined) {
        return false;
    }
    if ((now_ms - _quarantine_ms) < quarantine_length_ms()) {
        return true;
    }
    // window expired, a new failure starts a new (longer) window
    _quarantined = false;
    return false;
}

uint32_t AP_NavEKF_SourceMonitor::quarantine_length_ms() const
{
    uint32_t length = QUARANTINE_MIN_MS;
    for (uint8_t i = 1; i < _quarantine_count; i++) {
        if (length >= QUARANTINE_MAX_MS / 2) {
            return QUARANTINE_MAX_MS;
        }
        length *= 2;
    }
    return length;
}
