-- GPL-3.0-or-later. GPS Hold v0.19a atomic configuration; raw CLI integers.
local native={cmd=0x4F0A,fields={
    {key="gps_hold_active",kind="U8",min=0,max=1,default=0,title="Flight authority (0/1)",scale=1,unit="",section="Mode & Activation"},
    {key="gps_hold_upright_only",kind="U8",min=0,max=1,default=1,title="Upright only (0/1)",scale=1,unit="",section="Mode & Activation"},
    {key="gps_hold_vertical_only",kind="U8",min=0,max=1,default=0,title="Vertical only (0/1)",scale=1,unit="",section="Mode & Activation"},
    {key="gps_hold_aux_channel",kind="U8",min=0,max=13,default=0,title="AUX channel",scale=1,unit="",section="Mode & Activation"},
    {key="gps_hold_aux_min_us",kind="U16",min=900,max=2100,default=1700,title="AUX min",scale=1,unit=" us",section="Mode & Activation"},
    {key="gps_hold_aux_max_us",kind="U16",min=900,max=2100,default=2100,title="AUX max",scale=1,unit=" us",section="Mode & Activation"},
    {key="gps_hold_min_rpm",kind="U16",min=1,max=6000,default=1000,title="Min GPS Hold RPM",scale=1,unit=" RPM",section="Mode & Activation"},
    {key="gps_hold_sensor_delay_ms",kind="U16",min=0,max=300,default=200,title="Sensor delay",scale=1,unit=" ms",section="Sensor Fusion"},
    {key="gps_hold_declination_deg",kind="S16",min=-180,max=180,default=0,title="Declination",scale=1,unit=" deg",section="Sensor Fusion"},
    {key="gps_hold_baro_drift_tau_s",kind="U16",min=0,max=600,default=0,title="GPS altitude tau (0=off)",scale=1,unit=" s",section="Sensor Fusion"},
    {key="gps_hold_slew_tracking_tolerance_pct",kind="U16",min=0,max=100,default=30,title="Tracking tolerance",scale=1,unit="%",section="Position Control"},
    {key="gps_hold_radial_kp_x100",kind="U16",min=1,max=1000,default=100,title="Radial P",scale=100,unit="s^-2",section="Position Control"},
    {key="gps_hold_radial_ki_x100",kind="U16",min=0,max=1000,default=20,title="Radial I",scale=100,unit="s^-3",section="Position Control"},
    {key="gps_hold_radial_kd_x100",kind="U16",min=0,max=1000,default=200,title="Radial D",scale=100,unit="s^-1",section="Position Control"},
    {key="gps_hold_axial_kp_x100",kind="U16",min=1,max=1000,default=400,title="Axial P",scale=100,unit="s^-2",section="Position Control"},
    {key="gps_hold_axial_ki_x100",kind="U16",min=0,max=1000,default=30,title="Axial I",scale=100,unit="s^-3",section="Position Control"},
    {key="gps_hold_axial_kd_x100",kind="U16",min=0,max=1000,default=560,title="Axial D",scale=100,unit="s^-1",section="Position Control"},
    {key="gps_hold_braking_accel_max_x10",kind="U16",min=10,max=1000,default=100,title="Max braking accel",scale=1,unit=" m/s^2 x10",section="Motion Limits"},
    {key="gps_hold_braking_accel_min_x10",kind="U16",min=0,max=1000,default=20,title="Min braking accel",scale=1,unit=" m/s^2 x10",section="Motion Limits"},
    {key="gps_hold_slew_horz_accel_x10",kind="U16",min=10,max=1000,default=20,title="Horiz max accel",scale=1,unit=" m/s^2 x10",section="Motion Limits"},
    {key="gps_hold_braking_jerk_x10",kind="U32",min=10,max=655350,default=500,title="Braking jerk",scale=1,unit=" m/s^3 x10",section="Motion Limits"},
    {key="gps_hold_braking_time_ms",kind="U16",min=1,max=65535,default=1000,title="Braking T",scale=1,unit=" ms",section="Motion Limits"},
    {key="gps_hold_brake_exit_velocity_x_10",kind="U16",min=1,max=20,default=6,title="Brake exit velocity",scale=1,unit=" m/s x10",section="Motion Limits"},
    {key="gps_hold_settle_ms",kind="U16",min=5,max=3000,default=300,title="Settle time",scale=1,unit=" ms",section="Motion Limits"},
    {key="gps_hold_max_angular_rate_x10",kind="U16",min=10,max=5000,default=3000,title="Max angular rate",scale=1,unit=" deg/s x10",section="Motion Limits"},
    {key="gps_hold_max_angular_accel_x10",kind="U16",min=10,max=50000,default=5000,title="Max angular accel",scale=1,unit=" deg/s^2 x10",section="Motion Limits"},
    {key="gps_hold_max_horz_slew_velocity_x10",kind="U16",min=10,max=200,default=70,title="Max horz slew velocity",scale=1,unit=" m/s x10",section="Motion Limits"},
    {key="gps_hold_max_vert_slew_velocity_x10",kind="U16",min=0,max=50,default=50,title="Max vert slew velocity",scale=1,unit=" m/s x10",section="Motion Limits"},
    {key="gps_hold_min_vert_slew_velocity_x_10",kind="U16",min=0,max=50,default=3,title="Min vert slew velocity",scale=1,unit=" m/s x10",section="Motion Limits"},
    {key="gps_hold_hover_pitch_x_10",kind="U16",min=1,max=200,default=50,title="Hover collective",scale=1,unit=" deg x10",section="Heli Model"},
    {key="gps_hold_align_collective_start_deg",kind="U16",min=1,max=90,default=45,title="Collective start",scale=1,unit=" deg",section="Collective & Recovery"},
    {key="gps_hold_align_collective_full_deg",kind="U16",min=0,max=89,default=15,title="Collective full",scale=1,unit=" deg",section="Collective & Recovery"},
    {key="gps_hold_engage_ms",kind="U16",min=0,max=3000,default=200,title="Engage blend",scale=1,unit=" ms",section="Collective & Recovery"},
    {key="gps_hold_collective_deadband_x_10",kind="U16",min=1,max=50,default=30,title="Collective deadband",scale=1,unit=" deg x10",section="Collective & Recovery"},
    {key="gps_hold_cyclic_deadband_pct",kind="U16",min=0,max=25,default=2,title="Cyclic deadband",scale=1,unit=" %",section="Collective & Recovery"},
    {key="gps_hold_integral_accel_max_x10",kind="U16",min=0,max=1000,default=30,title="Max integral accel",scale=10,unit="m/s^2",section="Position Control"},
    {key="gps_hold_tilt_low_deg",kind="U16",min=0,max=90,default=45,title="Low speed tilt",scale=1,unit=" deg",section="Motion Limits"},
    {key="gps_hold_tilt_low_speed_x10",kind="U32",min=0,max=655340,default=70,title="Low tilt speed",scale=1,unit=" m/s x10",section="Motion Limits"},
    {key="gps_hold_tilt_high_speed_x10",kind="U32",min=10,max=655350,default=130,title="Full tilt speed",scale=1,unit=" m/s x10",section="Motion Limits"},
    {key="gps_hold_airflow_comp_pct",kind="U16",min=0,max=100,default=100,title="Airflow compensation",scale=1,unit=" %",section="Heli Model"},
    {key="gps_hold_rotor_radius_mm",kind="U16",min=1,max=65535,default=250,title="Effective rotor radius",scale=1,unit=" mm",section="Heli Model"},
    {key="gps_hold_slew_horz_decel_x10",kind="U16",min=0,max=1000,default=20,title="Horiz max decel",scale=1,unit=" m/s^2 x10",section="Motion Limits"},
    {key="gps_hold_slew_horz_accel_time_x10",kind="U16",min=0,max=1000,default=30,title="Horiz accel time",scale=1,unit=" s x10",section="Motion Limits"},
    {key="gps_hold_slew_horz_decel_time_x10",kind="U16",min=0,max=1000,default=10,title="Horiz decel time",scale=1,unit=" s x10",section="Motion Limits"},
    {key="gps_hold_slew_horz_accel_jerk_x10",kind="U16",min=0,max=1000,default=25,title="Horiz accel jerk",scale=1,unit=" m/s^3 x10",section="Motion Limits"},
    {key="gps_hold_slew_horz_decel_jerk_x10",kind="U16",min=0,max=1000,default=25,title="Horiz decel jerk",scale=1,unit=" m/s^3 x10",section="Motion Limits"},
    {key="gps_hold_accel_ff_pct",kind="U16",min=0,max=1000,default=100,title="Accel feedforward",scale=1,unit=" %",section="Position Control"},
    {key="gps_hold_slew_vert_accel_x10",kind="U16",min=0,max=1000,default=30,title="Vert max accel",scale=1,unit=" m/s^2 x10",section="Motion Limits"},
    {key="gps_hold_slew_vert_decel_x10",kind="U16",min=0,max=1000,default=50,title="Vert max decel",scale=1,unit=" m/s^2 x10",section="Motion Limits"},
    {key="gps_hold_slew_vert_accel_time_x10",kind="U16",min=0,max=1000,default=10,title="Vert accel time",scale=1,unit=" s x10",section="Motion Limits"},
    {key="gps_hold_slew_vert_decel_time_x10",kind="U16",min=0,max=1000,default=5,title="Vert decel time",scale=1,unit=" s x10",section="Motion Limits"},
    {key="gps_hold_slew_vert_accel_jerk_x10",kind="U16",min=0,max=1000,default=50,title="Vert accel jerk",scale=1,unit=" m/s^3 x10",section="Motion Limits"},
    {key="gps_hold_slew_vert_decel_jerk_x10",kind="U16",min=0,max=1000,default=100,title="Vert decel jerk",scale=1,unit=" m/s^3 x10",section="Motion Limits"},
    {key="dshot_throttle_deadband",kind="U8",min=0,max=200,default=0,title="DShot deadband",scale=1,unit=" % x10",section="Throttle Settings"},
    {key="arming_throttle_threshold",kind="U8",min=0,max=100,default=0,title="Arming threshold",scale=1,unit=" % x10",section="Throttle Settings"},
    {key="gps_box_aux_channel",kind="U8",min=0,max=13,default=0,title="Box AUX",scale=1,unit="",section="Box Mode"},
    {key="gps_box_aux_min_us",kind="U16",min=900,max=2100,default=1300,title="Box AUX min",scale=1,unit=" us",section="Box Mode"},
    {key="gps_box_aux_max_us",kind="U16",min=900,max=2100,default=1699,title="Box AUX max",scale=1,unit=" us",section="Box Mode"},
    {key="gps_box_left",kind="U16",min=0,max=500,default=5,title="Left",scale=1,unit=" m",section="Box Mode"},
    {key="gps_box_right",kind="U16",min=0,max=500,default=5,title="Right",scale=1,unit=" m",section="Box Mode"},
    {key="gps_box_forward",kind="U16",min=0,max=500,default=10,title="Forward",scale=1,unit=" m",section="Box Mode"},
    {key="gps_box_rear",kind="U16",min=0,max=500,default=5,title="Rear",scale=1,unit=" m",section="Box Mode"},
    {key="gps_box_floor",kind="S16",min=-100,max=499,default=-5,title="Floor",scale=1,unit=" m",section="Box Mode"},
    {key="gps_box_ceiling",kind="S16",min=1,max=500,default=5,title="Ceiling",scale=1,unit=" m",section="Box Mode"},
    {key="gps_hold_override_pct",kind="U8",min=0,max=100,default=5,title="Stick override",scale=1,unit="%",section="Mode & Activation"},
    {key="gps_waypoint_aux_channel",kind="U8",min=0,max=13,default=0,title="AUX channel",scale=1,unit="",section="Waypoint"},
    {key="gps_waypoint_aux_min_us",kind="U16",min=900,max=2100,default=1700,title="GO min",scale=1,unit="us",section="Waypoint"},
    {key="gps_waypoint_aux_max_us",kind="U16",min=900,max=2100,default=2100,title="GO max",scale=1,unit="us",section="Waypoint"},
    {key="gps_waypoint_forward_x10",kind="S16",min=-5000,max=5000,default=0,title="Forward",scale=10,unit="m",section="Waypoint"},
    {key="gps_waypoint_right_x10",kind="S16",min=-5000,max=5000,default=0,title="Right",scale=10,unit="m",section="Waypoint"},
    {key="gps_waypoint_up_x10",kind="S16",min=-5000,max=5000,default=0,title="Up",scale=10,unit="m",section="Waypoint"},
    {key="gps_waypoint_velocity_x10",kind="U16",min=1,max=200,default=10,title="Desired velocity",scale=10,unit="m/s",section="Waypoint"},
    {key="gps_waypoint_position_tolerance_cm",kind="U16",min=10,max=500,default=50,title="Position tolerance",scale=100,unit="m",section="Waypoint"},
    {key="gps_waypoint_velocity_tolerance_x10",kind="U16",min=1,max=20,default=3,title="Velocity tolerance",scale=10,unit="m/s",section="Waypoint"},
    {key="gps_hold_drag_x_pct",kind="U16",min=0,max=100,default=26,title="Drag X @ 20 m/s",scale=1,unit="%",section="Heli Model"},
    {key="gps_hold_drag_y_pct",kind="U16",min=0,max=100,default=43,title="Drag Y @ 20 m/s",scale=1,unit="%",section="Heli Model"},
    {key="gps_hold_drag_z_pct",kind="U16",min=0,max=100,default=21,title="Drag Z @ 20 m/s",scale=1,unit="%",section="Heli Model"},
    {key="gps_waypoint_arm_min_us",kind="U16",min=900,max=2100,default=1300,title="ARM min",scale=1,unit="us",section="Waypoint"},
    {key="gps_waypoint_arm_max_us",kind="U16",min=900,max=2100,default=1699,title="ARM max",scale=1,unit="us",section="Waypoint"},
    {key="gps_waypoint_bench_test",kind="U8",min=0,max=1,default=0,title="Bench Test Mode",scale=1,unit="",section="Waypoint"},
    {key="gps_waypoint_auto_yaw",kind="U8",min=0,max=1,default=0,title="Auto Yaw",scale=1,unit="",section="Waypoint"},
    {key="gps_waypoint_yaw_p_x100",kind="U16",min=1,max=1000,default=200,title="Yaw P Gain",scale=100,unit="s^-1",section="Waypoint"},
    {key="gps_waypoint_yaw_max_rate",kind="U16",min=1,max=500,default=120,title="Max Yaw Rate",scale=1,unit="deg/s",section="Waypoint"},
    {key="gps_waypoint_heading_tolerance",kind="U16",min=1,max=45,default=5,title="Heading Tolerance",scale=1,unit="deg",section="Waypoint"},
    {key="gps_hold_min_brake_speed_x10",kind="U16",min=10,max=200,default=30,title="Min brake speed",scale=1,unit=" m/s x10",section="Motion Limits"},
    {key="gps_hold_max_entry_angle_deg",kind="U16",min=0,max=80,default=45,title="Max entry angle",scale=1,unit=" deg",section="Motion Limits"},
    {key="gps_hold_thrust_trim_gain_pct",kind="U16",min=0,max=300,default=100,title="Thrust trim gain",scale=1,unit="%",section="Motion Limits"},
}}
local groups={native}
local function encode(g,values)
    local bytes={71,72,19}
    local v={}
    for i,f in ipairs(g.fields) do
        local x=values[i]
        if type(x)~="number" or x~=math.floor(x) or x<f.min or x>f.max then return nil end
        v[f.key]=x
        if x<0 then x=x+65536 end
        bytes[#bytes+1]=x%256
        if f.kind~="U8" then bytes[#bytes+1]=math.floor(x/256)%256 end
        if f.kind=="U32" then
            bytes[#bytes+1]=math.floor(x/65536)%256
            bytes[#bytes+1]=math.floor(x/16777216)%256
        end
    end
    if v.gps_box_aux_min_us>=v.gps_box_aux_max_us or v.gps_box_floor>=v.gps_box_ceiling or v.gps_box_left+v.gps_box_right==0 or v.gps_box_forward+v.gps_box_rear==0
       or v.gps_hold_aux_min_us>=v.gps_hold_aux_max_us
       or v.gps_waypoint_aux_min_us>=v.gps_waypoint_aux_max_us
       or v.gps_waypoint_arm_min_us>=v.gps_waypoint_arm_max_us
       or (v.gps_waypoint_aux_channel~=0 and not (v.gps_waypoint_arm_max_us<v.gps_waypoint_aux_min_us or v.gps_waypoint_aux_max_us<v.gps_waypoint_arm_min_us))
       or v.gps_hold_align_collective_full_deg>=v.gps_hold_align_collective_start_deg
       or v.gps_hold_braking_accel_min_x10>v.gps_hold_braking_accel_max_x10
       or v.gps_hold_tilt_low_speed_x10>=v.gps_hold_tilt_high_speed_x10
       or (v.gps_hold_max_vert_slew_velocity_x10>0 and v.gps_hold_min_vert_slew_velocity_x_10>v.gps_hold_max_vert_slew_velocity_x10) then return nil end
    return bytes
end
local function decode(g,bytes)
    if type(bytes)~="table" or #bytes~=172 or bytes[1]~=71 or bytes[2]~=72 or bytes[3]~=19 then return nil end
    local v,p={},4
    for i,f in ipairs(g.fields) do
        local x=bytes[p];p=p+1
        if f.kind~="U8" then
            x=x+256*bytes[p];p=p+1
            if f.kind=="S16" and x>=32768 then x=x-65536 end
            if f.kind=="U32" then x=x+65536*bytes[p]+16777216*bytes[p+1];p=p+2 end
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
local simulated
local function defaults(g)
    local values={}
    for i,f in ipairs(g.fields) do values[i]=f.default end
    return values
end
local function read(g,ok,fail)
    request(g.cmd,{},encode(g,simulated or defaults(g)),function(buf)
        local values=decode(g,buf)
        if values then ok(values) else fail() end
    end,fail)
end
local function disarmed(ok,fail)
    request(101,{}, {0,0,0,0,0,0,0,0,0,0},function(buf)
        if #buf>=10 and buf[7]%2==0 then ok() else fail() end
    end,fail)
end
local function commit(values,ok,fail)
    local payload=encode(native,values[1])
    if not payload or #payload~=172 then fail();return end
    request(0x4F0B,payload,{},function()
        if rf2.runningInSimulator then simulated=values[1] end
        ok()
    end,fail)
end
return {groups=groups,encode=encode,decode=decode,defaults=defaults,
        read=read,disarmed=disarmed,commit=commit}
