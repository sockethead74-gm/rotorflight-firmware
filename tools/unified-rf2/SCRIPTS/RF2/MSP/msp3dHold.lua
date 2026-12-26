-- GPL-3.0-or-later. UP3 native hold transaction; UP2 groups remain compatible.
local legacy = rf2.useApi("mspUnified")
local native = {cmd=0x4F08, fields={
        { key="hold3d_active", kind="U8", min=0, max=1, default=0, title="Native control (0/1)", scale=1, unit="", section="Mode" },
        { key="hold3d_upright_only", kind="U8", min=0, max=1, default=1, title="Upright only (0/1)", scale=1, unit="", section="Mode" },
        { key="hold3d_vertical_only", kind="U8", min=0, max=1, default=0, title="Vertical only (0/1)", scale=1, unit="", section="Mode" },
        { key="hold3d_hover_adapt", kind="U8", min=0, max=1, default=0, title="Hover adapt (0/1)", scale=1, unit="", section="Mode" },
        { key="hold3d_pos_kp", kind="U16", min=1, max=1000, default=100, title="Position Kp", scale=100, unit="", section="Position & velocity gains" },
        { key="hold3d_vel_kp", kind="U16", min=1, max=1000, default=200, title="Horizontal Kp", scale=100, unit="", section="Position & velocity gains" },
        { key="hold3d_vel_ki", kind="U16", min=0, max=1000, default=30, title="Horizontal Ki", scale=100, unit="", section="Position & velocity gains" },
        { key="hold3d_vel_kd", kind="U16", min=0, max=1000, default=0, title="Horizontal Kd", scale=100, unit="", section="Position & velocity gains" },
        { key="hold3d_vel_z_kp", kind="U16", min=1, max=1000, default=200, title="Vertical Kp", scale=100, unit="", section="Position & velocity gains" },
        { key="hold3d_vel_z_ki", kind="U16", min=0, max=1000, default=30, title="Vertical Ki", scale=100, unit="", section="Position & velocity gains" },
        { key="hold3d_vel_z_kd", kind="U16", min=0, max=1000, default=0, title="Vertical Kd", scale=100, unit="", section="Position & velocity gains" },
        { key="hold3d_braking_accel", kind="U16", min=1, max=2000, default=1000, title="Braking accel", scale=100, unit=" m/s^2", section="Motion limits" },
        { key="hold3d_slew_accel", kind="U16", min=1, max=2000, default=300, title="Slew accel", scale=100, unit=" m/s^2", section="Motion limits" },
        { key="hold3d_max_angular_rate", kind="U16", min=1, max=500, default=300, title="Max angular rate", scale=1, unit=" deg/s", section="Motion limits" },
        { key="hold3d_max_angular_accel", kind="U16", min=1, max=5000, default=1500, title="Max angular accel", scale=1, unit=" deg/s^2", section="Motion limits" },
        { key="hold3d_brake_exit_speed", kind="U16", min=1, max=200, default=30, title="Brake exit speed", scale=100, unit=" m/s", section="Motion limits" },
        { key="hold3d_settle_ms", kind="U16", min=5, max=3000, default=300, title="Settle time", scale=1, unit=" ms", section="Motion limits" },
        { key="hold3d_engage_ms", kind="U16", min=0, max=3000, default=200, title="Engage blend", scale=1, unit=" ms", section="Motion limits" },
        { key="hold3d_align_collective_start_deg", kind="U16", min=1, max=90, default=45, title="Collective start", scale=1, unit=rf2.units.degrees, section="Collective & recovery" },
        { key="hold3d_align_collective_full_deg", kind="U16", min=0, max=89, default=15, title="Collective full", scale=1, unit=rf2.units.degrees, section="Collective & recovery" },
        { key="hold3d_hover_up", kind="U16", min=1, max=200, default=50, title="Hover upright", scale=10, unit=rf2.units.degrees, section="Collective & recovery" },
        { key="hold3d_hover_inv", kind="U16", min=1, max=200, default=50, title="Hover inverted (mag)", scale=10, unit=rf2.units.degrees, section="Collective & recovery" },
        { key="hold3d_min_pitch", kind="S16", min=-200, max=-1, default=-100, title="Min collective", scale=10, unit=rf2.units.degrees, section="Collective & recovery" },
        { key="hold3d_max_pitch", kind="S16", min=1, max=200, default=100, title="Max collective", scale=10, unit=rf2.units.degrees, section="Collective & recovery" },
        { key="hold3d_min_rpm", kind="U16", min=1, max=6000, default=1000, title="Min headspeed", scale=1, unit=" RPM", section="Collective & recovery" },
        { key="hold3d_baro_drift_tau_s", kind="U16", min=0, max=600, default=0, title="GPS altitude tau", scale=1, unit=" s", section="Estimator (0 = off)" },
}}
local groups = {legacy.groups[1],legacy.groups[2],legacy.groups[3],native}
local function encode(g,values)
    if g ~= native then return legacy.encode(g,values) end
    local bytes = {85,80,3}
    local v = {}
    for i,f in ipairs(g.fields) do
        local x=values[i]
        if type(x)~="number" or x~=math.floor(x) or x<f.min or x>f.max then return nil end
        v[f.key]=x
        if x<0 then x=x+65536 end
        bytes[#bytes+1]=x%256
        if f.kind~="U8" then bytes[#bytes+1]=math.floor(x/256) end
    end
    if v.hold3d_align_collective_full_deg>=v.hold3d_align_collective_start_deg or
       v.hold3d_hover_up>v.hold3d_max_pitch or
       v.hold3d_hover_inv> -v.hold3d_min_pitch then return nil end
    return bytes
end
local function decode(g,bytes)
    if g~=native then return legacy.decode(g,bytes) end
    if type(bytes)~="table" or #bytes~=51 or bytes[1]~=85 or bytes[2]~=80 or bytes[3]~=3 then return nil end
    local v,p={},4
    for i,f in ipairs(g.fields) do
        local x=bytes[p];p=p+1
        if f.kind~="U8" then
            x=x+256*bytes[p];p=p+1
            if f.kind=="S16" and x>=32768 then x=x-65536 end
        end
        v[i]=x
    end
    if not encode(g,v) then return nil end
    return v
end
local function request(command,payload,sim,ok,fail)
    rf2.mspQueue:add({command=command,payload=payload,simulatorResponse=sim,
        maxRetries=3,processReply=function(_,buf) ok(buf) end,
        errorHandler=function() fail() end})
end
local simulated={}
local function defaults(g)
    local values={}
    for i,f in ipairs(g.fields) do values[i]=f.default end
    return values
end
local function read(g,ok,fail)
    request(g.cmd,{},encode(g,simulated[g.cmd] or defaults(g)),function(buf)
        local values=decode(g,buf)
        if values then ok(values) else fail() end
    end,fail)
end
local function commit(values,ok,fail)
    local payload={85,80,3}
    for gi,g in ipairs(groups) do
        local bytes=encode(g,values[gi])
        if not bytes then fail();return end
        for i=4,#bytes do payload[#payload+1]=bytes[i] end
    end
    if #payload~=103 then fail();return end
    request(0x4F09,payload,{},function()
        if rf2.runningInSimulator then
            for gi,g in ipairs(groups) do simulated[g.cmd]=values[gi] end
        end
        ok()
    end,fail)
end
return {groups=groups,encode=encode,decode=decode,defaults=defaults,
        read=read,disarmed=legacy.disarmed,commit=commit}
