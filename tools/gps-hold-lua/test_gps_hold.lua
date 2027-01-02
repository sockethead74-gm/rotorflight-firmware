rf2={units={degrees=" deg"}}
local api=dofile("tools/gps-hold-lua/SCRIPTS/RF2/MSP/mspGpsHold.lua")
local g=api.groups[1]
local v=api.defaults(g)
assert(#g.fields==87 and #v==87)
local data=api.encode(g,v)
assert(#data==172 and data[1]==71 and data[2]==72 and data[3]==19)
local q=api.decode(g,data)
for i,x in ipairs(v) do assert(q[i]==x) end
local idx={}
for i,f in ipairs(g.fields) do idx[f.key]=i end
assert(v[idx.gps_hold_min_brake_speed_x10]==30 and v[idx.gps_hold_max_entry_angle_deg]==45 and v[idx.gps_hold_thrust_trim_gain_pct]==100)
assert(v[idx.gps_hold_drag_x_pct]==26 and v[idx.gps_hold_max_angular_accel_x10]==5000)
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
print("GPS Hold v0.19a Lua schema, signed values and validation passed")

-- Mock the page: every parameter is a single row with raw integer entry and suffix.
rf2.useApi=function() return api end
rf2.radio={template="mock",yMinLimit=20}
rf2.executeScript=function() return {margin=8,lineSpacing=22,tableSpacing={header=10},listSpacing={field=200}} end
local page=dofile("tools/gps-hold-lua/SCRIPTS/RF2/PAGES/gps_hold.lua")
assert(page.title=="GPS Hold v0.19a")
assert(#page.fields==63 and #page.labels==62*3+35)
for i=2,#page.fields do
    local f=page.fields[i]
    assert(f.data.unit=="" and f.sp and f.w)
    local cols={}
    for _,l in ipairs(page.labels) do if l.y==f.y and l.bold==false then cols[#cols+1]=l end end
    assert(#cols==3 and cols[1].x>f.sp+f.w and cols[2].x>cols[1].x and cols[3].x>cols[2].x)
    if i>2 then assert(f.y>page.fields[i-1].y) end
end
local at={}
for i,f in ipairs(page.fields) do at[f.t or ""]=i end
assert(at["Min brake speed"]==at["Braking jerk"]+1 and at["Max entry angle"]==at["Min brake speed"]+1 and at["Thrust trim gain"]==at["Max entry angle"]+1)
print("GPS Hold v0.19a Lua five-column layout passed (mock only)")

local boxPage=dofile("tools/gps-hold-lua/SCRIPTS/RF2/PAGES/gps_box.lua")
assert(boxPage.title=="GPS Box v0.19a" and #boxPage.fields==10)
assert(#boxPage.labels==9*3+5)
rf2.loadSettings=function() return {} end
rf2.apiVersion=12.09
local pages=dofile("tools/gps-hold-lua/SCRIPTS/RF2/pages.lua")
local found={}
for _,p in ipairs(pages) do found[p.script]=p.title end
assert(found.gps_hold=="GPS Hold v0.19a" and found.gps_box=="GPS Box v0.19a" and found.gps_waypoint=="GPS Waypoint v0.19a")
local manifest=assert(loadfile("tools/gps-hold-lua/SCRIPTS/RF2/COMPILE/scripts.lua"))
local compiled={}
for i=1,200 do local file=manifest(i);if not file then break end;compiled[file]=true end
assert(compiled["/SCRIPTS/RF2/PAGES/gps_hold.lua"] and compiled["/SCRIPTS/RF2/PAGES/gps_box.lua"] and compiled["/SCRIPTS/RF2/PAGES/gps_waypoint.lua"])
-- Simulated atomic commit preserves parameters hidden on the other page.
local current=api.defaults(g)
api.read=function(_,ok) local copy={table.unpack(current)};ok(copy) end
api.disarmed=function(ok) ok() end
api.commit=function(v,ok) current={table.unpack(v[1])};ok() end
rf2.onPageReady=function() end;rf2.setWaitMessage=function() end
rf2.gpsHoldSaveResult=function(_,ok,msg) assert(ok,msg) end
boxPage:read();boxPage.fields[5].data.value=7;boxPage:write()
assert(current[idx.gps_box_left]==7)
for i=1,55 do assert(current[i]==g.fields[i].default) end
page:read();page.fields[2].data.value=1;page:write()
assert(current[idx.gps_box_left]==7 and current[idx.gps_hold_active]==1)
print("Both menus registered, separate page edits preserve other parameters: PASS")

local waypointPage=dofile("tools/gps-hold-lua/SCRIPTS/RF2/PAGES/gps_waypoint.lua")
assert(waypointPage.title=="GPS Waypoint v0.19a" and #waypointPage.fields==17 and #waypointPage.labels==16*3+5)
waypointPage:read();waypointPage.fields[7].data.value=-30;waypointPage:write()
assert(current[idx.gps_waypoint_forward_x10]==-30 and current[idx.gps_box_left]==7 and current[idx.gps_hold_active]==1)
assert(current[idx.gps_waypoint_bench_test]==0);waypointPage:read();waypointPage.fields[13].data.value=1;waypointPage:write();assert(current[idx.gps_waypoint_bench_test]==1)
assert(current[idx.gps_waypoint_auto_yaw]==0 and current[idx.gps_waypoint_yaw_p_x100]==200 and
       current[idx.gps_waypoint_yaw_max_rate]==120 and current[idx.gps_waypoint_heading_tolerance]==5)
waypointPage:read();waypointPage.fields[14].data.value=1;waypointPage.fields[16].data.value=180;waypointPage:write()
assert(current[idx.gps_waypoint_auto_yaw]==1 and current[idx.gps_waypoint_yaw_max_rate]==180 and current[idx.gps_waypoint_bench_test]==1)
print("Waypoint menu and signed coordinate/auto yaw atomic transaction: PASS")
