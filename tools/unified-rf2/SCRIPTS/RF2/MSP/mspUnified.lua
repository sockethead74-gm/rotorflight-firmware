-- GPL-3.0-or-later. Unified v0.3 MSP schema; little endian, raw CLI units.
local groups = {
    { cmd = 20224, fields = {
        { key = "position_p", kind = "U8", min = 0, max = 200, default = 30, title = "Kp", scale = 1, unit = "" },
        { key = "position_i", kind = "U8", min = 0, max = 200, default = 30, title = "Ki", scale = 1, unit = "" },
        { key = "position_d", kind = "U8", min = 0, max = 200, default = 10, title = "Kd", scale = 1, unit = "" },
        { key = "position_a", kind = "U8", min = 0, max = 200, default = 10, title = "Ka", scale = 1, unit = "" },
        { key = "max_angle", kind = "U8", min = 5, max = 50, default = 25, title = "Max tilt", scale = 1, unit = rf2.units.degrees },
        { key = "brake_max_angle", kind = "U8", min = 5, max = 50, default = 45, title = "Brake tilt", scale = 1, unit = rf2.units.degrees },
        { key = "brake_exit_speed", kind = "U16", min = 5, max = 100, default = 20, title = "Brake exit", scale = 100, unit = " m/s" },
        { key = "slew_max_speed", kind = "U16", min = 5, max = 200, default = 65, title = "Max Horz Velocity", scale = 10, wireMultiplier = 10, unit = " m/s" },
        { key = "slew_deadband", kind = "U8", min = 0, max = 25, default = 2, title = "Stick deadband", scale = 1, unit = "%" },
        { key = "gps_delay_ms", kind = "U16", min = 0, max = 300, default = 200, title = "GPS delay", scale = 1, unit = " ms" },
        { key = "declination_deg", kind = "S16", min = -180, max = 180, default = 0, title = "Declination", scale = 1, unit = rf2.units.degrees },
        { key = "aux", kind = "U8", min = 0, max = 13, default = 0, title = "AUX channel", scale = 1, unit = "" },
        { key = "aux_min_us", kind = "U16", min = 900, max = 2100, default = 1700, title = "AUX min", scale = 1, unit = " us" },
        { key = "aux_max_us", kind = "U16", min = 900, max = 2100, default = 2100, title = "AUX max", scale = 1, unit = " us" },
    } },
    { cmd = 20226, fields = {
        { key = "kp", kind = "U16", min = 0, max = 1000, default = 300, title = "Kp", scale = 1, unit = "" },
        { key = "ki", kind = "U16", min = 0, max = 1000, default = 100, title = "Ki", scale = 1, unit = "" },
        { key = "kd", kind = "U16", min = 0, max = 1000, default = 0, title = "Kd", scale = 1, unit = "" },
        { key = "altitude_kp", kind = "U16", min = 0, max = 500, default = 100, title = "Altitude Kp", scale = 1, unit = "" },
        { key = "hover_pitch", kind = "U16", min = 1, max = 300, default = 50, title = "Hover collective", scale = 10, unit = rf2.units.degrees },
        { key = "min_pitch", kind = "S16", min = -300, max = 0, default = -30, title = "Min collective", scale = 10, unit = rf2.units.degrees },
        { key = "max_v", kind = "U16", min = 1, max = 500, default = 50, title = "Correction speed", scale = 100, unit = " m/s" },
        { key = "move_speed", kind = "U16", min = 0, max = 50, default = 50, title = "Max Vert Velocity", scale = 10, wireMultiplier = 10, unit = " m/s" },
        { key = "min_move_speed", kind = "U8", min = 0, max = 50, default = 3, title = "Min Vert Velocity", scale = 10, unit = " m/s" },
        { key = "deadband", kind = "U16", min = 1, max = 50, default = 30, title = "Collective deadband", scale = 10, unit = rf2.units.degrees },
        { key = "max_tilt_deg", kind = "U8", min = 5, max = 75, default = 60, title = "Max tilt", scale = 1, unit = rf2.units.degrees },
        { key = "engage_ms", kind = "U16", min = 0, max = 2000, default = 200, title = "Engage time", scale = 1, unit = " ms" },
        { key = "min_rpm", kind = "U16", min = 0, max = 10000, default = 1300, title = "Min headspeed", scale = 1, unit = " RPM" },
        { key = "tilt_comp", kind = "U8", min = 0, max = 100, default = 50, title = "Tilt comp", scale = 1, unit = "%" },
        { key = "aux", kind = "U8", min = 0, max = 13, default = 0, title = "AUX channel", scale = 1, unit = "" },
        { key = "aux_min_us", kind = "U16", min = 900, max = 2100, default = 1700, title = "AUX min", scale = 1, unit = " us" },
        { key = "aux_max_us", kind = "U16", min = 900, max = 2100, default = 2100, title = "AUX max", scale = 1, unit = " us" },
    } },
    { cmd = 20228, fields = {
        { key = "dshotThrottleDeadband", kind = "U8", min = 0, max = 200, default = 0, title = "DShot deadband", scale = 10, unit = "%" },
        { key = "throttle_threshold", kind = "U8", min = 0, max = 100, default = 0, title = "Arming threshold", scale = 10, unit = "%" },
    } },
}
local function encode(group, values)
    local buf = {85, 80, 2}
    for i, f in ipairs(group.fields) do
        local v = values[i]
        if type(v) ~= "number" or v ~= math.floor(v) or v < f.min or v > f.max then return nil end
        v = v * (f.wireMultiplier or 1)
        if f.kind == "U8" then
            buf[#buf+1] = v
        else
            if v < 0 then v = v + 65536 end
            buf[#buf+1] = v % 256
            buf[#buf+1] = math.floor(v / 256)
        end
    end
    if group.cmd ~= 0x4F04 and values[#values-1] >= values[#values] then return nil end
    if group.cmd == 0x4F02 and values[8] > 0 and values[9] > values[8] then return nil end
    return buf
end
local function decode(group, buf)
    if type(buf) ~= "table" or buf[1] ~= 85 or buf[2] ~= 80 or buf[3] ~= 2 then return nil end
    local values, p = {}, 4
    for i, f in ipairs(group.fields) do
        if buf[p] == nil then return nil end
        local v = buf[p]
        p = p + 1
        if f.kind ~= "U8" then
            if buf[p] == nil then return nil end
            v = v + 256 * buf[p]
            p = p + 1
            if f.kind == "S16" and v >= 32768 then v = v - 65536 end
        end
        values[i] = math.floor(v / (f.wireMultiplier or 1) + 0.5)
    end
    if p ~= #buf + 1 or not encode(group, values) then return nil end
    return values
end
local function defaults(group)
    local values = {}
    for i,f in ipairs(group.fields) do values[i] = f.default end
    return values
end
local function request(command, payload, sim, ok, fail)
    rf2.mspQueue:add({command=command, payload=payload, simulatorResponse=sim,
        maxRetries=3, processReply=function(_,buf) ok(buf) end,
        errorHandler=function() fail() end})
end
local simulated = {}
local function read(group, ok, fail)
    request(group.cmd, {}, encode(group, simulated[group.cmd] or defaults(group)), function(buf)
        local values = decode(group, buf)
        if values then ok(values) else fail() end
    end, fail)
end
local function disarmed(ok, fail)
    request(101, {}, {0,0,0,0,0,0,0,0,0,0}, function(buf)
        if #buf >= 10 and buf[7] % 2 == 0 then ok() else fail() end
    end, fail)
end
local function commit(values, ok, fail)
    local payload = {85,80,2}
    for gi,g in ipairs(groups) do
        local bytes = encode(g, values[gi])
        if not bytes then fail(); return end
        for i=4,#bytes do payload[#payload+1]=bytes[i] end
    end
    request(0x4F06, payload, {}, function()
        if rf2.runningInSimulator then
            for gi,g in ipairs(groups) do simulated[g.cmd]=values[gi] end
        end
        ok()
    end, fail)
end
return {groups=groups, encode=encode, decode=decode, defaults=defaults, read=read, disarmed=disarmed, commit=commit}
