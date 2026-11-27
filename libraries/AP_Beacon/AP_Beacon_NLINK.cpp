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

// debug
#include <stdio.h>
#include <AP_SerialManager/AP_SerialManager.h>

static int32_t read_i24_le(const uint8_t *p)
{
    return ((int32_t)p[2] << 24 | (int32_t)p[1] << 16 | (int32_t)p[0] << 8) >> 8;
}

AP_Beacon_NLINK::AP_Beacon_NLINK(AP_Beacon &frontend) :
    _frontend(frontend)
{
    const AP_SerialManager &serialmanager = AP::serialmanager();
    uart = serialmanager.find_serial(AP_SerialManager::SerialProtocol_Beacon, 0);
    if (uart == nullptr) {
        return;
    }

    uart->begin(serialmanager.find_baudrate(AP_SerialManager::SerialProtocol_Beacon, 0));
}

void AP_Beacon_NLINK::update()
{
    if (uart == nullptr) {
        return;                       // 没配 SERIALn_PROTOCOL=13
    }

    // 关键：一次最多处理 1024 字节，防止 400Hz 任务被长帧拖爆（预算 200µs）
    uint32_t nbytes = MIN(uart->available(), (uint32_t)1024);
    while (nbytes-- > 0) {
        const int16_t b = uart->read();
        if (b < 0) {
            break;                    // 读失败就退出，别死循环
        }
        parse_byte((uint8_t)b);       // 一字节一字节喂给状态机
    }
}


ParseState _state = ParseState::HEADER;

uint8_t  _header;          // 0x55 
uint8_t  _func_mark;
uint16_t _frame_len;       // 整帧长度（含帧头、含校验）
uint16_t _idx;
uint8_t  _buf[128];        // 至少能放下你支持的最长帧
uint32_t _last_update_ms;

void AP_Beacon_NLINK::parse_byte(uint8_t b)
{
    switch (_state) {
    case ParseState::HEADER:
        if (b == 0x55) {
            _idx = 0;
            _header = b;
            _buf[_idx++] = _header;
            _state = ParseState::FUNC_MARK;
        }
        break;

    case ParseState::FUNC_MARK:
        if (b == 0x01) {
            _func_mark = b;
            _buf[_idx++] = _func_mark;
            _state = ParseState::PAYLOAD;
            _frame_len = 128; 
        }
        break;

    case ParseState::PAYLOAD:
        _buf[_idx++] = b;
        if (_idx >= _frame_len) {             // 收满整帧
            parse_frame();
            _state = ParseState::HEADER;
        }
        break;
    }
}

void AP_Beacon_NLINK::parse_frame()
{
    // 1) 先校验：前面所有字节累加，取低 8 位，必须等于最后一字节
    uint8_t sum = 0;
    for (uint16_t i = 0; i < _frame_len-1; i++) {
        sum += _buf[i];
    }
    if (sum != _buf[_frame_len - 1]) {
        return;                        // 校验失败，整帧丢弃
    }

    // 2) 再取字段（TAG_FRAME0：pos 在 index 4，int24 小端，单位 mm）
    if (_header == 0x55 && _func_mark == 0x01) {
        const float x = read_i24_le(&_buf[4])  * 0.001f;
        const float y = read_i24_le(&_buf[7])  * 0.001f;
        const float z = read_i24_le(&_buf[10]) * 0.001f;
        const float vel_x = read_i24_le(&_buf[13]) * 0.0001f;  
        const float vel_y = read_i24_le(&_buf[16]) * 0.0001f;   
        const float vel_z = read_i24_le(&_buf[19]) * 0.0001f;

        // NLink 是右手系(x前/y左/z上?) → 按你的实际标定决定轴向和符号
        const Vector3f pos_ned { x, y, z };

        set_vehicle_position(pos_ned, 0.2f);   // 基类函数，直接用
        _last_update_ms = AP_HAL::millis();
    }
}

bool AP_Beacon_NLINK::healthy()
{
    return (AP_HAL::millis() - _last_update_ms) < AP_BEACON_TIMEOUT_MS;
}

#endif  // AP_BEACON_ENABLED
