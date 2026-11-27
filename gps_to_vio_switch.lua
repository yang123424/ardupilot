--[[
  gps_to_vio_switch.lua
  GPS 优先、GPS 质量变差时自动切换到 VIO(ExternalNav)，GPS 恢复后自动切回。

  必要参数:
    SCR_ENABLE   = 1
    EK3_SRC1_*   = GPS      (主源, 索引 0)
    EK3_SRC2_*   = VIO(6)   (次源, 索引 1)
    RCx_OPTION   = 90       (EKF Source Set, 手动强制选源: 低=主源 中=次源)
    RCy_OPTION   = 300      (Scripting1, 高位=允许自动切换, 低位=不自动)

  本脚本用到的用户参数:
    SCR_USER1 = GPS 速度精度"好"的阈值 (m/s, 建议 0.5)  -> 低于它就切回 GPS
    SCR_USER2 = GPS 速度精度"坏"的阈值 (m/s, 建议 1.0)  -> 高于它就考虑切到 VIO
    SCR_USER3 = VIO 速度新息阈值 (m/s, 建议 0.5)        -> 超过说明 VIO 不可信
    SCR_USER4 = GPS 最少卫星数 (建议 10)

  滞回: 每 100ms 投一票, 连续 20 票(约 2s)才真正切换, 防止 GPS 抖动导致来回跳。

  另外每秒向地面站(MP -> Messages)发一条 VIO 质量报文, 格式:
    VIO OK q--- in0.12 dv0.08 ek0.08 S2/VIO
    - 等级 OK / DEG / BAD / STALE
    - q  = VIO 自报质量, 只有 VIO 发 ODOMETRY 才有值(VISION_POSITION_ESTIMATE 无此字段, 显示 ---)
    - in = 速度新息归一化 sigma (无量纲, <1 很一致, >3 明显不一致)
    - dv = 最大速度新息 (m/s), 即 SCR_USER3 判据用的原始量
    - ek = EKF 速度/水平位置检验比取最大 (0~1, 1 为拒收门限), 不含高度
    - hz = 高度检验比 (TOF/气压/VIO-Z), 只在 >= RPT_SHOW_HZ 时出现, 已从 VIO 质量里剥离
    - S  = 当前源集序号/位置源名
  阈值见顶部 RPT_* 常量; VISO_TYPE=0 时自动关闭上报。
]]

local SET_GPS = 0                 -- 主源
local SET_VIO = 1                 -- 次源
local VOTE_MAX = 20               -- 滞回票数
local LOOP_MS = 100               -- 主循环周期

local RPT_MS = 1000               -- 质量报文周期 (ms)
local RPT_WARN_SIGMA = 1.5        -- 新息 sigma 超此值判降级
local RPT_BAD_SIGMA = 3.0         -- 超此值判不可信
local RPT_WARN_EKF = 0.5          -- EKF 检验比超此值判降级
local RPT_BAD_EKF = 0.8           -- 超此值判不可信
local RPT_SHOW_HZ = 0.30          -- 高度检验比超此值才显示 hz (TOF/气压, 与 VIO 分开)
local RPT_SEV_BAD = 4             -- 不可信/丢数据时的消息等级(4=WARNING, 想全绿改 6)

local vote = 0                    -- <0 偏 GPS, >0 偏 VIO
local auto_mode = false           -- 自动切换是否使能
local last_applied = -1           -- 上一次实际下发的源集
local sw_src_prev = -1            -- 选源开关上一位置
local sw_auto_prev = -1           -- 自动开关上一位置
local params_ok = false
local last_report_ms = 0          -- 上次发质量报文的时间
local vo_checked = false          -- 是否已检查过 VISO_TYPE
local vo_enabled = false          -- VIO 是否已配置
local seen_data = false           -- 是否收到过 VIO 数据(决定 STALE 是否告警)

local p = { sacc_good = 0.5, sacc_bad = 1.0, innov_max = 0.5, sats_min = 10 }

local function log(msg)
    gcs:send_text(6, "gps2vio: " .. msg)
end

local function tune(source)
    if source == SET_GPS then
        notify:play_tune("L8C")
    else
        notify:play_tune("L16FFF")
    end
end

local function load_params()
    if params_ok then return true end
    local a = param:get('SCR_USER1')
    local b = param:get('SCR_USER2')
    local c = param:get('SCR_USER3')
    local d = param:get('SCR_USER4')
    if a and b and c and d then
        p.sacc_good = a
        p.sacc_bad = b
        p.innov_max = c
        p.sats_min = d
        params_ok = true
    end
    return params_ok
end

-- 返回: good (可切回 GPS), usable (勉强可用), 以及调试信息
local function gps_quality()
    local idx = gps:primary_sensor()
    if idx == nil then
        return false, false, 0, 0, 0
    end
    local sacc = gps:speed_accuracy(idx)
    local sats = gps:num_sats(idx) or 0
    local status = gps:status(idx) or 0
    local fix3d = status >= gps.GPS_OK_FIX_3D
    local good = fix3d and (sats >= p.sats_min) and (sacc ~= nil) and (sacc <= p.sacc_good)
    local usable = fix3d and (sats >= p.sats_min) and (sacc ~= nil) and (sacc <= p.sacc_bad)
    return good, usable, sacc or -1, sats, status
end

-- 读 VIO(源6) 的速度新息/方差, 无数据(500ms 超时)返回 nil
local function read_vio()
    local innov, var = ahrs:get_vel_innovations_and_variances_for_source(6)
    if (innov == nil) or (var == nil) then
        return nil
    end
    return innov, var
end

-- VIO 是否可信: 用 EKF 里 source 6 的速度新息判断 (判据不变, 仍是 m/s)
local function vio_usable()
    local innov = read_vio()
    if innov == nil then
        return false
    end
    local z = math.abs(innov:z())
    if z == 0.0 then
        return false                     -- 没有新数据, 新息恒为 0
    end
    local horiz = math.sqrt(innov:x() * innov:x() + innov:y() * innov:y())
    return (horiz <= p.innov_max) and (z <= p.innov_max)
end

-- 源集序号 -> 位置源名字 (0=NONE 3=GPS 4=Beacon 5=OptFlow 6=ExternalNav)
local function source_name(set)
    local src = param:get(string.format("EK3_SRC%d_POSXY", set))
    if src == nil then
        return "--"
    end
    if src == 6 then return "VIO" end
    if src == 3 then return "GPS" end
    if src == 5 then return "OF" end
    if src == 4 then return "BCN" end
    if src == 0 then return "NONE" end
    return "?"
end

local function axis_sigma(innov, var)
    if var < 1e-6 then
        var = 1e-6
    end
    return math.abs(innov) / math.sqrt(var)
end

-- 每秒一条 VIO 质量报文, 发到 GCS 消息栏 (MP -> Messages)
local function report_quality()
    -- 首次调用时确认 VIO 是否配置, 没配就永久关闭, 避免刷屏
    if not vo_checked then
        vo_checked = true
        local t = param:get("VISO_TYPE")
        vo_enabled = (t ~= nil) and (t > 0)
        if not vo_enabled then
            log("VISO_TYPE=0, VIO quality report off")
            return
        end
    end
    if not vo_enabled then
        return
    end

    local healthy = (visual_odom ~= nil) and visual_odom:healthy()
    if healthy then
        seen_data = true
    end

    local q = 0
    if visual_odom ~= nil then
        q = visual_odom:quality()
    end

    local sigma, dv
    local innov, var = read_vio()
    if innov ~= nil then
        dv = math.max(math.abs(innov:x()), math.abs(innov:y()), math.abs(innov:z()))
        sigma = math.max(axis_sigma(innov:x(), var:x()),
                         axis_sigma(innov:y(), var:y()),
                         axis_sigma(innov:z(), var:z()))
    end

    -- EKF 速度/水平位置检验比, 0~1, 1 为拒收门限
    -- 高度检验比单独取, 不并入 ek: TOF/气压的质量不能算进 VIO 质量
    local ek = 0.0
    local hz = 0.0
    local vv, pv, hv = ahrs:get_variances()
    if vv ~= nil then
        ek = math.max(vv, pv or 0.0)
        hz = hv or 0.0
    end

    -- 定级: STALE(没数据) / BAD / DEG / OK
    local grade = "OK"
    local sev = 6
    if not healthy then
        grade = "STALE"
        sev = (seen_data and RPT_SEV_BAD) or 6      -- 从没连上过就不报警
    elseif (sigma ~= nil) and ((ek >= RPT_BAD_EKF) or (sigma >= RPT_BAD_SIGMA)) then
        grade = "BAD"
        sev = RPT_SEV_BAD
    elseif (sigma ~= nil) and ((ek >= RPT_WARN_EKF) or (sigma >= RPT_WARN_SIGMA)) then
        grade = "DEG"
    elseif (sigma == nil) and (ek >= RPT_WARN_EKF) then
        grade = "DEG"
    end

    local qs
    if q < 0 then
        qs = "ERR"
    elseif q == 0 then
        qs = "---"
    else
        qs = string.format("%d", q)
    end

    local inset = (sigma ~= nil) and string.format("%.2f", sigma) or "--"
    local dvset = (dv ~= nil) and string.format("%.2f", dv) or "--"
    local hzstr = ""
    if hz >= RPT_SHOW_HZ then
        hzstr = string.format(" hz%.1f", hz)     -- 高度(TOF/气压)单独显示, 不影响定级
    end
    local set = (ahrs:get_posvelyaw_source_set() or 0) + 1

    gcs:send_text(sev, string.format("VIO %s q%s in%s dv%s ek%.2f%s S%d/%s",
                                     grade, qs, inset, dvset, ek, hzstr, set, source_name(set)))
end

local function apply_source(set)
    if set ~= last_applied then
        ahrs:set_posvelyaw_source_set(set)
        last_applied = set
        local name = (set == SET_GPS) and "GPS" or "VIO"
        log("switched to source " .. string.format("%d", set + 1) .. " (" .. name .. ")")
        tune(set)
    end
end

local function update()
    -- 1Hz VIO 质量报文: 与切源逻辑解耦, 参数未就绪也照常上报
    -- pcall 保护: 报文本身出错不能把切源脚本带崩
    local now = millis()
    if (now < last_report_ms) or (now - last_report_ms >= RPT_MS) then
        last_report_ms = now
        local ok, err = pcall(report_quality)
        if not ok then
            vo_enabled = false
            log("quality report disabled: " .. tostring(err))
        end
    end

    if not load_params() then
        return update, 1000
    end

    -- 开关检查
    local ch_src = rc:find_channel_for_option(90)
    local ch_auto = rc:find_channel_for_option(300)
    if (ch_src == nil) and (ch_auto == nil) then
        log("RCx_OPTION=90 or 300 not set")
        return update, 1000
    end

    -- 启动时同步一次当前活动源集
    if last_applied < 0 then
        last_applied = ahrs:get_posvelyaw_source_set() or SET_GPS
    end

    local gps_good, gps_usable, sacc, sats, status = gps_quality()
    local vio_ok = vio_usable()

    -- 投票: 负 -> GPS, 正 -> VIO
    if gps_good then
        vote = math.max(vote - 1, -VOTE_MAX)
    elseif gps_usable and not vio_ok then
        vote = math.max(vote - 1, -VOTE_MAX)          -- GPS 还能用, VIO 又不可信, 留在 GPS
    elseif (not gps_usable) and vio_ok then
        vote = math.min(vote + 1, VOTE_MAX)
    end

    -- 目标源
    local target = -1
    if vote <= -VOTE_MAX then
        target = SET_GPS
    elseif vote >= VOTE_MAX then
        target = SET_VIO
    end

    -- 手动选源开关 (option 90), 优先级最高, 会关掉自动
    if ch_src ~= nil then
        local pos = ch_src:get_aux_switch_pos()
        if pos ~= sw_src_prev then
            sw_src_prev = pos
            auto_mode = false
            if pos == 0 then
                apply_source(SET_GPS)
            elseif pos == 1 then
                apply_source(SET_VIO)
            end
        end
    end

    -- 自动开关 (option 300)
    if ch_auto ~= nil then
        local apos = ch_auto:get_aux_switch_pos()
        if apos ~= sw_auto_prev then
            sw_auto_prev = apos
            if apos == 2 then
                auto_mode = true
                log(string.format("auto ON (sacc=%.2f sats=%d st=%d vio=%s)",
                        sacc, sats, status, tostring(vio_ok)))
            else
                auto_mode = false
                log("auto OFF")
            end
        end
    end

    -- 自动切换
    if auto_mode and (target >= 0) and (target ~= last_applied) then
        -- 保护: 切到 VIO 必须 VIO 可信; 切回 GPS 必须 GPS 可用
        if (target == SET_VIO and vio_ok) or (target == SET_GPS and gps_usable) then
            apply_source(target)
            vote = 0
        end
    end

    return update, LOOP_MS
end

return update()
