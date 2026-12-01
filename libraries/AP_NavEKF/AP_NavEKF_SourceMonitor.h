#pragma once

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

/*
  automatic switching between two EKF source sets, normally a GPS set and an
  ExternalNav (visual odometry) set

  The decision is based on the accuracy reported by the receiver (sAcc and
  hAcc), the EKF's own normalised velocity innovations and a minimum satellite
  count. HDOP is only used when the receiver reports no horizontal accuracy.

  This class holds no hardware dependencies: the quality samples are collected
  by AP_AHRS, so the decision logic can be reasoned about and tested on its
  own.
 */

#include <stdint.h>

// raw quality sample for one source, filled in by AP_AHRS
struct SourceQualitySample {
    bool valid_position;    // GPS: 3D fix. ExternalNav: always true
    bool fresh;             // data recently updated
    bool present;           // source device is alive (external nav healthy)
    bool active;            // this source set is the currently active one
    uint8_t sats;           // number of satellites (0 for external nav)
    bool have_sacc;
    float sacc;             // m/s
    bool have_hacc;
    float hacc;             // m
    bool have_vacc;
    float vacc;             // m
    bool have_hdop;
    float hdop;             // 1.0 is nominal
    bool innov_available;   // EKF has fresh velocity innovations for this source
    float innov_sigma;      // max normalised innovation, 1.0 is the EKF reject gate
    float innov_max;        // max absolute innovation in m/s
};

// evaluated quality of one source
struct SourceQuality {
    bool base;              // valid data: position, freshness and satellite count
    bool usable;            // accuracy makes it acceptable as a navigation source
    bool good;              // strict accuracy plus EKF innovation consistency
    float sacc;             // m/s, negative when the receiver does not report it
    float hacc;             // m, negative when the receiver does not report it
    uint8_t sats;
};

class AP_NavEKF_SourceMonitor
{
public:
    // thresholds for the quality checks, from the EK3_SRC_* parameters
    struct Thresholds {
        float sacc_good;    // m/s
        float sacc_bad;     // m/s
        float hacc_good;    // m
        float hacc_bad;     // m
        float sigma_bad;    // normalised velocity innovation
        uint8_t sats_min;
    };

    // evaluate the GPS source quality. Updates the quarantine state
    SourceQuality evaluate_gps(const SourceQualitySample &s, const Thresholds &thr, uint32_t now_ms);

    // evaluate the ExternalNav source quality
    static SourceQuality evaluate_extnav(const SourceQualitySample &s, const Thresholds &thr);

    // run the decision state machine, returns the source set to switch to, or
    // -1 when the active source set should be kept
    int8_t update(uint8_t active_set, uint8_t gps_set, uint8_t extnav_set,
                  const SourceQuality &gps, const SourceQuality &extnav,
                  uint32_t now_ms);

    // inform the monitor of a pilot commanded source set change
    void note_manual_switch(uint32_t now_ms) { _manual_ms = now_ms; _vote = 0; }

    // current vote, positive means prefer the external nav set
    int16_t vote() const { return _vote; }

private:
    bool quarantined(uint32_t now_ms);
    uint32_t quarantine_length_ms() const;

    int16_t _vote = 0;              // negative: prefer GPS, positive: prefer external nav
    uint32_t _last_switch_ms = 0;   // 0 = never switched
    uint32_t _manual_ms = 0;        // last pilot commanded source set change
    uint32_t _quarantine_ms = 0;    // time the current quarantine started
    uint8_t _quarantine_count = 0;  // number of consecutive quarantines
    bool _quarantined = false;
};
