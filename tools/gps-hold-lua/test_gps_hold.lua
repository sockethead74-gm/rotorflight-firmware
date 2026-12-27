rf2={units={degrees=" deg"}}
local api=dofile("tools/gps-hold-lua/SCRIPTS/RF2/MSP/mspGpsHold.lua")
local g=api.groups[1]
local v=api.defaults(g)
assert(#g.fields==43 and #v==43)
local data=api.encode(g,v)
assert(#data==83 and data[1]==71 and data[2]==72 and data[3]==6)
local q=api.decode(g,data)
for i,x in ipairs(v) do assert(q[i]==x) end
local idx={}
for i,f in ipairs(g.fields) do idx[f.key]=i end
assert(v[idx.gps_hold_jerk]==50 and v[idx.gps_hold_vel_ki]==60)
assert(v[idx.gps_hold_vel_z_kp]==150 and g.fields[idx.gps_hold_vel_z_kp].scale==1)
assert(v[idx.gps_hold_d_filter_ms]==50 and v[idx.gps_hold_tilt_low_speed]==7)
v[idx.gps_hold_jerk]=100
v[idx.gps_hold_declination_deg]=-7
v[idx.gps_hold_braking_accel_max]=100
assert(api.decode(g,api.encode(g,v))[idx.gps_hold_declination_deg]==-7)
data[1]=85;assert(api.decode(g,data)==nil)
v[idx.gps_hold_braking_accel_max]=1
assert(api.encode(g,v)==nil)
print("GPS Hold v0.6 Lua schema, signed values and validation passed")
