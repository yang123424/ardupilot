--[[
  gps_to_vio_switch.lua
  GPS 优先、GPS 质量变差时自动切换到 VIO(ExternalNav)，GPS 恢复后自动切回。

  必要参数:
    SCR_ENABLE   = 1
    EK3_SRC1_*   = GPS      (主源, 索引 0)
    EK3_SRC2_*   = VIO(6)   (次源, 索引 1)
    RCx_OPTION   = 90       (EKF Source Set, 手动强制选源: 低=主源 中=次源)
    RCy_OPTION   = 300      (Scripting1, 高位=允许自动切换, 低位=不自动)

  用户参数 (留 0 或没设置就用括号里的默认值, 改阈值不必重烧脚本):
    SCR_USER1 = GPS 速度精度 sAcc 好门限 (m/s, 默认 0.7)  -> 低于它才算好, 可以切回
    SCR_USER2 = GPS 速度精度 sAcc 坏门限 (m/s, 默认 1.5)  -> 高于它判 GPS 不可用
    SCR_USER3 = 速度新息归一化 sigma 上限 (默认 1.0, 1.0 就是 EKF 自己的拒收门限)
    SCR_USER4 = GPS 最少卫星数 (默认 6, 与 EKF 内部一致; 不建议设到 10 以上)
    SCR_USER5 = GPS 水平精度 hAcc 好门限 (m, 默认 2.5)
    SCR_USER6 = GPS 水平精度 hAcc 坏门限 (m, 默认 5.0)

  GPS 质量怎么判 (为什么不拿 HDOP/VDOP 当主判据, 见文件末尾的说明):
    1. 硬门限: 3D 定位 + 数据新鲜(<1.5s) + 卫星数 >= SCR_USER4
    2. 主判据: GPS 模块自报的 sAcc / hAcc, 这两个值本身已经是 DOP x 测距误差的结果
    3. 交叉校验: EKF 里 GPS(源 3) 的速度新息 sigma 与绝对新息, 能抓多径/欺骗/位置漂
    4. HDOP 只在 GPS 模块不报 hAcc 时兜底(老的纯 NMEA 模块), 并自动过滤 0 / 65535 无效值
    GPS 模块不报 sAcc 时(纯 NMEA)速度维直接放过, 不会把 GPS 判死导致永远切不回来。

  滞回: 每 100ms 投一票, 连续 20 票(约 2s)才真正切换, 且两次自动切换至少间隔 5s。
        离开 GPS 要判坏, 切回 GPS 要判好, 中间态保持不动(天然双阈值)。
        VIO 不可信时反过来: 只要 GPS 还有 3D 定位就退回 GPS, 精度差也好过没有绝对基准。
        若 GPS 模块自报精度正常但 EKF 新息明确不认可(典型是欺骗/多径), 会把 GPS 隔离 30s,
        期间只算可用不算好; 每复发一次隔离时长翻倍(上限 5 分钟), 避免反复切源;
        隔离期内 VIO 若挂掉, 仍会自动退回 GPS(可用性不受影响)。

  报文:
    VIO OK q-- in0.12 dv0.08 ek0.08 S2/VIO        每秒一条
    GPS OK sa0.35 ha1.20 n12 ek0.08               每 2s 一条, 等级变化时立即发
    - 等级 OK / DEG / BAD / NOFIX / STALE
    - in = VIO 速度新息归一化 sigma (无量纲, <1 很一致, >3 明显不一致)
    - dv = VIO 最大速度新息 (m/s)
    - sa = sAcc (m/s) ; ha = hAcc (m) ; hd = HDOP(仅在没 hAcc 时) ; n = 卫星数
    - ek = EKF 速度/位置/高度检验比取最大 (0~1, 1 为拒收门限)
    - S  = 当前源集序号/位置源名
    垂直精度 vAcc 只在异常(>7.5m)时附带, 免得消息超过 GCS 的 50 字符上限。
]]

local SET_GPS = 0                 -- 主源
local SET_VIO = 1                 -- 次源
local VOTE_MAX = 20               -- 滞回票数
local LOOP_MS = 100               -- 主循环周期
local MIN_DWELL_MS = 5000         -- 两次自动切换的最小间隔, 防止在两侧来回跳
local INNOV_HOLD_MS = 30000       -- GPS 模块精度正常但 EKF 新息不认时, GPS 的隔离时长
local INNOV_HOLD_MAX = 300000     -- 隔离时长上限, 每次复发翻倍, 最长 5 分钟

local RPT_MS = 1000               -- VIO 质量报文周期 (ms)
local RPT_GPS_MS = 2000           -- GPS 质量报文周期 (ms)
local RPT_WARN_SIGMA = 1.5        -- 新息 sigma 超此值判降级
local RPT_BAD_SIGMA = 3.0         -- 超此值判不可信
local RPT_WARN_EKF = 0.5          -- EKF 检验比超此值判降级
local RPT_BAD_EKF = 0.8           -- 超此值判不可信
local RPT_SEV_BAD = 4             -- 不可信/丢数据时的消息等级(4=WARNING, 想全绿改 6)

local GPS_STALE_MS = 1500         -- GPS 超这么久没更新就判不可用(AP_GPS 自己要 4s 才置 NO_FIX)
local GPS_HDOP_GOOD = 200         -- 没 hAcc 时兜底: HDOP 好门限 (x100, 200 = 2.00)
local GPS_HDOP_BAD = 400          -- 没 hAcc 时兜底: HDOP 坏门限 (x100, 400 = 4.00)
local GPS_DV_MAX = 2.0            -- GPS 绝对速度新息上限 (m/s)
local VO_DV_MAX = 0.5             -- VIO 绝对速度新息上限 (m/s)
local VACC_WARN = 7.5             -- vAcc 异常只做提示, 不参与切源 (m)

local SRC_GPS = 3                 -- ahrs 新息接口的源编号: 3=GPS, 6=ExternalNav
local SRC_VIO = 6

local vote = 0                    -- <0 偏 GPS, >0 偏 VIO
local auto_mode = false           -- 自动切换是否使能
local last_applied = -1           -- 上一次实际下发的源集
local last_switch_ms = 0          -- 上一次实际切换的时间
local innov_bad_at = 0            -- 上次 EKF 明确不认可 GPS 新息的时间(隔离用)
local innov_quarantined = false   -- 当前是否在隔离期内
local innov_hold_n = 0            -- 连续第几次触发隔离(用来逐次延长)
local sw_src_prev = -1            -- 选源开关上一位置
local sw_auto_prev = -1           -- 自动开关上一位置
local params_ok = false
local params_logged = false
local last_report_ms = 0          -- 上次发 VIO 报文的时间
local last_gps_report_ms = 0      -- 上次发 GPS 报文的时间
local last_gps_grade = ""         -- 上次 GPS 等级, 变化时立即上报
local vo_checked = false          -- 是否已检查过 VISO_TYPE
local vo_enabled = false          -- VIO 是否已配置
local seen_data = false           -- 是否收到过 VIO 数据(决定 STALE 是否告警)
local seen_fix = false            -- 是否拿到过 3D 定位(决定 NOFIX 是否告警)

local p = { sacc_good = 0.7, sacc_bad = 1.5, sigma_bad = 1.0,
            sats_min = 6, hacc_good = 2.5, hacc_bad = 5.0 }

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

-- uint32 毫秒差, 处理计数回绕
local function elapsed_ms(now, then_ms)
    if (then_ms == nil) or (then_ms == 0) then
        return 4294967295
    end
    if now >= then_ms then
        return now - then_ms
    end
    return 4294967295 - then_ms + now
end

-- 定时器是否到期, 处理回绕; 还没发过(last==0)时立即到期
local function due(now, last, period)
    if last == 0 then
        return true
    end
    if now < last then
        return true
    end
    return (now - last) >= period
end

-- 参数留 0 或没设置就用脚本内默认值, 免得忘了设 SCR_USERx 时阈值全 0
local function pick(v, dflt)
    if (v == nil) or (v <= 0) then
        return dflt
    end
    return v
end

local function load_params()
    if params_ok then
        return true
    end
    local a = param:get("SCR_USER1")
    local b = param:get("SCR_USER2")
    local c = param:get("SCR_USER3")
    local d = param:get("SCR_USER4")
    if (a == nil) or (b == nil) or (c == nil) or (d == nil) then
        return false
    end
    p.sacc_good = pick(a, 0.7)
    p.sacc_bad  = pick(b, 1.5)
    p.sigma_bad = pick(c, 1.0)
    p.sats_min  = pick(d, 6)
    p.hacc_good = pick(param:get("SCR_USER5"), 2.5)
    p.hacc_bad  = pick(param:get("SCR_USER6"), 5.0)

    -- 合理性: 坏门限必须大于好门限, 否则滞回会退化成来回跳
    if p.sacc_bad <= p.sacc_good then
        p.sacc_bad = p.sacc_good * 2.0
    end
    if p.hacc_bad <= p.hacc_good then
        p.hacc_bad = p.hacc_good * 2.0
    end
    if p.sats_min < 4 then
        p.sats_min = 4
    end
    if p.sats_min > 12 then
        p.sats_min = 12
    end

    params_ok = true
    if not params_logged then
        params_logged = true
        log(string.format("thr sa%.1f/%.1f ha%.1f/%.1f sg%.2f n%d",
                          p.sacc_good, p.sacc_bad, p.hacc_good, p.hacc_bad,
                          p.sigma_bad, p.sats_min))
    end
    return true
end

local function axis_sigma(innov, var)
    if var < 1e-6 then
        var = 1e-6
    end
    return math.abs(innov) / math.sqrt(var)
end

-- 某个源的速度新息: 返回 (归一化 sigma 最大值, 绝对新息最大值), 没数据返回 nil
-- 注意: EKF 只在新息超时 500ms 时返回 nil, 不需要再自己猜数据有没有到
local function innov_stats(source)
    local innov, var = ahrs:get_vel_innovations_and_variances_for_source(source)
    if (innov == nil) or (var == nil) then
        return nil, nil
    end
    local sigma = math.max(axis_sigma(innov:x(), var:x()),
                           axis_sigma(innov:y(), var:y()),
                           axis_sigma(innov:z(), var:z()))
    local dv = math.max(math.abs(innov:x()), math.abs(innov:y()), math.abs(innov:z()))
    return sigma, dv
end

-- EKF 速度/位置/高度检验比取最大, 0~1, 1 为拒收门限
local function ekf_test_ratio()
    local vv, pv, hv = ahrs:get_variances()
    if vv == nil then
        return 0.0
    end
    return math.max(vv, pv or 0.0, hv or 0.0)
end

-- EKF 对 GPS 速度新息的态度: ok / bad / nodata
-- 只有 EKF 正把 GPS 当源时才有新息, 用 VIO 时接口返回 nil
local function gps_innov_state()
    local sigma, dv = innov_stats(SRC_GPS)
    if sigma == nil then
        return "nodata"
    end
    if (sigma <= p.sigma_bad) and (dv <= GPS_DV_MAX) then
        return "ok"
    end
    return "bad"
end

-- GPS 模块自报精度正常、EKF 新息却明确不认可 => 之后一段时间只算可用, 不算好
-- 复发一次就翻倍, 避免在"模块自报精度不可信"的情况下反复切源
local function innov_quarantine()
    if innov_bad_at == 0 then
        return false
    end
    local hold = math.min(INNOV_HOLD_MS * (2 ^ math.max(innov_hold_n - 1, 0)), INNOV_HOLD_MAX)
    if elapsed_ms(millis(), innov_bad_at) < hold then
        return true
    end
    innov_quarantined = false      -- 隔离窗口已过, 下次复发可以再延长
    return false
end

-- 返回一张表: good(可切回) usable(至少还能用) 以及各类原始量
local function gps_quality()
    local q = { good = false, usable = false, base = false, sats = 0, status = 0 }

    local idx = gps:primary_sensor()
    if idx == nil then
        return q
    end

    q.status = gps:status(idx) or 0
    q.sats   = gps:num_sats(idx) or 0
    q.sacc   = gps:speed_accuracy(idx)        -- m/s, 不支持则为 nil
    q.hacc   = gps:horizontal_accuracy(idx)   -- m,   不支持则为 nil
    q.vacc   = gps:vertical_accuracy(idx)     -- m,   不支持则为 nil

    -- HDOP 是 x100 的整数, 0 表示没报, 65535(GPS_UNKNOWN_DOP) 表示未知
    local h = gps:get_hdop(idx) or 0
    if (h > 0) and (h < 60000) then
        q.hdop = h * 0.01
    end

    local fix3d = q.status >= gps.GPS_OK_FIX_3D
    if fix3d then
        seen_fix = true
    end

    -- 1) 硬门限: 3D 定位 + 数据新鲜 + 卫星数
    --    AP_GPS 要 4s 无数据才把 status 置 NO_FIX, 这里自己判得更早
    local fresh = elapsed_ms(millis(), gps:last_fix_time_ms(idx)) < GPS_STALE_MS
    if (not fix3d) or (not fresh) or (q.sats < p.sats_min) then
        return q
    end
    q.base = true      -- 至少有 3D 定位且在更新, 精度够不够另说

    -- 2) 速度维: 有 sAcc 就按 sAcc, 没有(纯 NMEA)不判死
    local vel_ok, vel_usable = true, true
    if q.sacc ~= nil then
        vel_ok     = q.sacc <= p.sacc_good
        vel_usable = q.sacc <= p.sacc_bad
    end

    -- 3) 位置维: hAcc 优先, 拿不到才退回 HDOP
    local pos_ok, pos_usable = true, true
    if q.hacc ~= nil then
        pos_ok     = q.hacc <= p.hacc_good
        pos_usable = q.hacc <= p.hacc_bad
    elseif q.hdop ~= nil then
        pos_ok     = q.hdop <= GPS_HDOP_GOOD * 0.01
        pos_usable = q.hdop <= GPS_HDOP_BAD * 0.01
    end

    -- 4) 交叉校验: EKF 自己认不认这份 GPS
    local innov_ok
    local istate = gps_innov_state()
    if istate == "ok" then
        innov_ok = true
        if last_applied == SET_GPS then
            innov_bad_at = 0                       -- 确认恢复正常, 解除隔离
            innov_quarantined = false
            innov_hold_n = 0
        end
    elseif istate == "nodata" then
        innov_ok = (last_applied ~= SET_GPS)       -- 在用 GPS 却拿不到新息 => 判坏
    else
        innov_ok = false
        if last_applied == SET_GPS then
            innov_bad_at = millis()                -- GPS 模块没说差, 但 EKF 不认, 记下来
            if not innov_quarantined then
                innov_quarantined = true
                innov_hold_n = innov_hold_n + 1    -- 复发一次就多隔离一会儿
            end
        end
    end

    q.usable = vel_usable and pos_usable and innov_ok
    -- 判好还要避开隔离期, 否则精度指标一恢复就立刻切回去, 形成来回跳
    q.good   = q.usable and vel_ok and pos_ok and (not innov_quarantine())
    return q
end

-- VIO 是否可信: 新息接口自带 500ms 超时, 再叠加归一化与绝对双限
local function vio_usable()
    local sigma, dv = innov_stats(SRC_VIO)
    if sigma == nil then
        return false
    end
    return (sigma <= p.sigma_bad) and (dv <= VO_DV_MAX)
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

-- 每秒一条 VIO 质量报文, 发到 GCS 消息栏 (MP -> Messages)
local function report_vio()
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

    local sigma, dv = innov_stats(SRC_VIO)
    local ek = ekf_test_ratio()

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

    local inset = "---"
    local dvset = "---"
    if sigma ~= nil then
        inset = string.format("%.2f", sigma)
        dvset = string.format("%.2f", dv)
    end

    local set = (ahrs:get_posvelyaw_source_set() or 0) + 1

    gcs:send_text(sev, string.format("VIO %s q%s in%s dv%s ek%.2f S%d/%s",
                                     grade, qs, inset, dvset, ek, set, source_name(set)))
end

local function gps_grade(q)
    if q.status < gps.GPS_OK_FIX_3D then
        return "NOFIX", (seen_fix and RPT_SEV_BAD) or 6
    end
    if not q.usable then
        return "BAD", RPT_SEV_BAD
    end
    if not q.good then
        return "DEG", 6
    end
    return "OK", 6
end

-- GPS 质量报文, 只报 GPS 模块自报精度与 EKF 检验比, 不掺 DOP(DOP 是兜底量)
local function report_gps(q, grade, sev)
    local sa = "--"
    if q.sacc ~= nil then
        sa = string.format("%.2f", q.sacc)
    end

    local pos = "ha--"
    if q.hacc ~= nil then
        pos = string.format("ha%.2f", q.hacc)
    elseif q.hdop ~= nil then
        pos = string.format("hd%.2f", q.hdop)
    end

    local msg = string.format("GPS %s sa%s %s n%d ek%.2f",
                              grade, sa, pos, q.sats, ekf_test_ratio())

    -- 垂直精度只在异常时附带, 保证消息不超过 50 字符
    if (q.vacc ~= nil) and (q.vacc > VACC_WARN) then
        msg = msg .. string.format(" va%.1f", q.vacc)
    end
    gcs:send_text(sev, msg)
end

local function apply_source(set, why)
    if set ~= last_applied then
        ahrs:set_posvelyaw_source_set(set)
        last_applied = set
        last_switch_ms = millis()
        local name = (set == SET_GPS) and "GPS" or "VIO"
        local extra = (why ~= nil) and (" " .. why) or ""
        log("switched to source " .. string.format("%d", set + 1) .. " (" .. name .. ")" .. extra)
        tune(set)
    end
end

local function update()
    local now = millis()

    -- 1Hz VIO 质量报文: 与切源逻辑解耦, 参数未就绪也照常上报
    -- pcall 保护: 报文本身出错不能把切源脚本带崩
    if due(now, last_report_ms, RPT_MS) then
        last_report_ms = now
        local ok, err = pcall(report_vio)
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

    local gq = gps_quality()
    local vio_ok = vio_usable()
    local grade, gsev = gps_grade(gq)

    -- GPS 报文: 2s 一条, 等级变化时立即发
    if (grade ~= last_gps_grade) or due(now, last_gps_report_ms, RPT_GPS_MS) then
        last_gps_grade = grade
        last_gps_report_ms = now
        local ok, err = pcall(report_gps, gq, grade, gsev)
        if not ok then
            log("gps report error: " .. tostring(err))
        end
    end

    -- 投票: 负 -> GPS, 正 -> VIO
    if gq.good then
        vote = math.max(vote - 1, -VOTE_MAX)
    elseif (not vio_ok) and gq.base then
        -- VIO 不可信: 只要 GPS 还有 3D 定位就偏向 GPS(精度差也好过没有绝对基准)
        vote = math.max(vote - 1, -VOTE_MAX)
    elseif (not gq.usable) and vio_ok then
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
                apply_source(SET_GPS, "manual")
            elseif pos == 1 then
                apply_source(SET_VIO, "manual")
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
                log(string.format("auto ON gps=%s vio=%s sa%s ha%s n%d",
                                  gq.good and "ok" or (gq.usable and "deg" or "bad"),
                                  vio_ok and "ok" or "bad",
                                  (gq.sacc ~= nil) and string.format("%.2f", gq.sacc) or "--",
                                  (gq.hacc ~= nil) and string.format("%.2f", gq.hacc) or "--",
                                  gq.sats))
            else
                auto_mode = false
                log("auto OFF")
            end
        end
    end

    -- 自动切换: 两次切换至少间隔 MIN_DWELL_MS
    -- (GPS 模块精度好但 EKF 新息一直不认时, 靠这个间隔避免两侧来回跳)
    local dwell_ok = (last_switch_ms == 0) or (elapsed_ms(now, last_switch_ms) >= MIN_DWELL_MS)
    if auto_mode and dwell_ok and (target >= 0) and (target ~= last_applied) then
        -- 保护: 切到 VIO 必须 VIO 可信; 切回 GPS 要求 GPS 可用,
        -- 或者 VIO 已经不可信(GPS 哪怕精度差也要退回去, 否则一直在 VIO 上死推)
        if (target == SET_VIO) and vio_ok then
            apply_source(SET_VIO, "degraded")
            vote = 0
        elseif (target == SET_GPS) and (gq.usable or ((not vio_ok) and gq.base)) then
            apply_source(SET_GPS, (not gq.usable) and "fallback" or "recovered")
            vote = 0
        end
    end

    return update, LOOP_MS
end

return update()

--[[
  为什么不用 HDOP/VDOP 当主判据 (ArduPilot 自己的做法见下面):
  1) 预解锁阶段 EK3_GPS_CHECK(默认 31) 才用 HDoP>2.5 和星数<6, 阈值在
     AP_NavEKF3_VehicleStatus.cpp 的 calcGpsGoodToAlign();
     飞行中 calcGpsGoodForFlight() 只用 sAcc(1.0/1.5 滞回)、vAcc、以及
     velTestRatio/posTestRatio(0.7/1.0) 这些新息检验比, 完全没有 DOP。
  2) u-blox NAV-PVT 与 DroneCAN 里 vdop 直接等于 pdop, 拿不到真实的垂直 DOP;
     想在水平/垂直上分别判, 数据本身就不成立。
  3) DOP 只是几何因子, 不含测距误差; GPS 模块的 sAcc/hAcc 已经是 DOP x UERE 的成品,
     有 hAcc 就没有理由再退回去看 DOP。
  4) RTK 固定解时 HDOP 常在 2.5 以上而实际厘米级(DOP 会误杀);
     多径/欺骗时 DOP 可能很漂亮而位置已经偏(DOP 抓不到) —— 后者只有新息能发现。
  5) 星数只影响 EKF 的观测噪声权重: >=6 加权 1.0, ==5 加权 1.4, <=4 加权 2.0,
     所以 10 颗星的门限是过严的, 6 才和 EKF 内部一致。
]]
