rf2={units={degrees=" deg"}}
local api=dofile("tools/gps-hold-lua/SCRIPTS/RF2/MSP/mspGpsHold.lua")
local g=api.groups[1]
local v=api.defaults(g)
assert(#g.fields==55 and #v==55)
local data=api.encode(g,v)
assert(#data==113 and data[1]==71 and data[2]==72 and data[3]==10)
local q=api.decode(g,data)
for i,x in ipairs(v) do assert(q[i]==x) end
local idx={}
for i,f in ipairs(g.fields) do idx[f.key]=i end
assert(v[idx.gps_hold_braking_jerk_x10]==500 and v[idx.gps_hold_radial_ki_x100]==20)
assert(v[idx.gps_hold_axial_kp_x100]==400 and g.fields[idx.gps_hold_axial_kp_x100].scale==100)
assert(v[idx.gps_hold_integral_accel_max_x10]==30 and v[idx.gps_hold_tilt_low_speed_x10]==70)
assert(v[idx.gps_hold_slew_vert_decel_x10]==50 and v[idx.gps_hold_slew_vert_decel_jerk_x10]==100)
assert(v[idx.gps_hold_max_horz_slew_velocity_x10]==70 and v[idx.gps_hold_max_vert_slew_velocity_x10]==50)
v[idx.gps_hold_tilt_high_speed_x10]=655350
v[idx.gps_hold_braking_jerk_x10]=655350
v[idx.gps_hold_declination_deg]=-7
v[idx.gps_hold_braking_accel_max_x10]=1000
assert(api.decode(g,api.encode(g,v))[idx.gps_hold_declination_deg]==-7)
data[1]=85;assert(api.decode(g,data)==nil)
v[idx.gps_hold_braking_accel_max_x10]=1
assert(api.encode(g,v)==nil)
print("GPS Hold v0.10 Lua schema, signed values and validation passed")

-- Mock the page: every parameter is a single row with raw integer entry and suffix.
rf2.useApi=function() return api end
rf2.radio={template="mock",yMinLimit=20}
rf2.executeScript=function() return {margin=8,lineSpacing=22,tableSpacing={header=10},listSpacing={field=200}} end
local page=dofile("tools/gps-hold-lua/SCRIPTS/RF2/PAGES/gps_hold.lua")
assert(page.title=="RF GPS Hold v0.10")
assert(#page.fields==#g.fields+1 and #page.labels==#g.fields*3+30)
for i=2,#page.fields do
    local f=page.fields[i]
    assert(f.data.unit=="" and f.sp and f.w)
    local cols={}
    for _,l in ipairs(page.labels) do if l.y==f.y and l.bold==false then cols[#cols+1]=l end end
    assert(#cols==3 and cols[1].x>f.sp+f.w and cols[2].x>cols[1].x and cols[3].x>cols[2].x)
    if i>2 then assert(f.y>page.fields[i-1].y) end
end
print("GPS Hold v0.10 Lua five-column layout passed (mock only)")
