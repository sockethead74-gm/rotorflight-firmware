-- Host-side Lua schema and page simulation; no rotor firmware compilation.
local root=arg[1] or "tools/unified-rf2/SCRIPTS/RF2"
local lastCommit, lastSave, committed
local apis={}
rf2={units={degrees="deg"},runningInSimulator=true,radio={template="mock",yMinLimit=0},
    mspQueue={},clock=function() return 0 end}
function rf2.useApi(name)
    if not apis[name] then apis[name]=dofile(root.."/MSP/"..name..".lua") end
    return apis[name]
end
function rf2.mspQueue:add(msg)
    if msg.command==0x4F09 then lastCommit=msg.payload;committed=true end
    assert(msg.simulatorResponse~=nil,"no simulated reply")
    msg.processReply(nil,msg.simulatorResponse)
end
function rf2.mspQueue:clear() end
function rf2.executeScript() return {margin=3,lineSpacing=10,tableSpacing={header=3},listSpacing={field=100}} end
function rf2.onPageReady() end
function rf2.setWaitMessage() end
function rf2.unifiedSaveResult(p,ok,msg) lastSave={ok,msg} end
local api=rf2.useApi("msp3dHold")
local g=api.groups[4]
local legacy=rf2.useApi("mspUnified")
local h,v=api.groups[1],api.groups[2]
local hs,vs=api.defaults(h),api.defaults(v)
assert(h.fields[8].scale==10 and hs[8]==65)
assert(v.fields[8].scale==10 and vs[8]==50)
hs[8]=67;vs[8]=42
local hw=assert(legacy.encode(h,hs)); local vw=assert(legacy.encode(v,vs))
assert(legacy.decode(h,hw)[8]==67 and legacy.decode(v,vw)[8]==42)
-- UP2 still sends 670 and 420 cm/s, regardless of the Lua field resolution.
assert(hw[12]+256*hw[13]==670 and vw[18]+256*vw[19]==420)
-- An older firmware returning 6.73 m/s rounds to 6.7 m/s.
hw[12]=673%256;hw[13]=math.floor(673/256)
assert(legacy.decode(h,hw)[8]==67)
assert(#g.fields==25)
local values={}
for i,k in ipairs(api.groups) do values[i]=api.defaults(k) end
local ix={}
for i,f in ipairs(g.fields) do ix[f.key]=i end
assert(values[4][ix.hold3d_pos_kp]==100)
assert(values[4][ix.hold3d_vel_kp]==200)
assert(values[4][ix.hold3d_vel_ki]==10)
assert(values[4][ix.hold3d_vel_kd]==26)
assert(values[4][ix.hold3d_vel_z_kp]==588)
assert(values[4][ix.hold3d_vel_z_ki]==196)
assert(values[4][ix.hold3d_vel_z_kd]==0)
assert(values[4][ix.hold3d_braking_accel_max]==1000)
assert(values[4][ix.hold3d_braking_accel_min]==200 and values[4][ix.hold3d_braking_time_ms]==1000)
assert(values[4][ix.hold3d_slew_accel]==300)
assert(values[4][ix.hold3d_baro_drift_tau_s]==0)
assert(values[4][ix.hold3d_active]==0)
assert(values[4][ix.hold3d_hover_pitch]==50 and not ix.hold3d_hover_inv and not ix.hold3d_hover_up)
local encoded=assert(api.encode(g,values[4]))
assert(#encoded==49)
local decoded=assert(api.decode(g,encoded))
for i,v in ipairs(values[4]) do assert(decoded[i]==v) end
local bad=api.defaults(g)
bad[ix.hold3d_align_collective_full_deg]=45
assert(not api.encode(g,bad))
bad=api.defaults(g);bad[ix.hold3d_braking_accel_max]=10001;assert(not api.encode(g,bad))
bad=api.defaults(g);bad[ix.hold3d_slew_accel]=10001;assert(not api.encode(g,bad))
bad=api.defaults(g);bad[ix.hold3d_braking_accel_max]=10000;bad[ix.hold3d_slew_accel]=10000
bad[ix.hold3d_braking_accel_min]=10001;assert(not api.encode(g,bad));bad[ix.hold3d_braking_accel_min]=200
local extreme=assert(api.decode(g,assert(api.encode(g,bad))))
assert(extreme[ix.hold3d_braking_accel_max]==10000 and extreme[ix.hold3d_slew_accel]==10000)
assert(not ix.hold3d_min_pitch and not ix.hold3d_max_pitch)
local page=dofile(root.."/PAGES/hold3d.lua")
page:read();assert(not page.readOnly)
local gainTitles={['Position Kp']=100,['Horizontal Kp']=200,['Horizontal Ki']=10,['Horizontal Kd']=26,['Vertical Kp']=588,['Vertical Ki']=196,['Vertical Kd']=0}
local gainCount=0
for _,field in ipairs(page.fields) do
    local wanted=gainTitles[field.t]
    if wanted~=nil then assert(field.data.value==wanted,field.t); gainCount=gainCount+1 end
end
assert(gainCount==7)
local edited={}
for _,f in ipairs(page.fields) do
    if f.t=="Max braking accel" then f.data.value=1200;edited.b=true end
    if f.t=="Min braking accel" then f.data.value=250;edited.m=true end
    if f.t=="Braking T" then f.data.value=1250;edited.t=true end
    if f.t=="Slew accel" then f.data.value=250;edited.s=true end
    if f.t=="Max Horz Velocity" then f.data.value=67;edited.x=true end
    if f.t=="Max Vert Velocity" then f.data.value=42;edited.z=true end
    if f.t=="Hover collective" then f.data.value=55;edited.h=true end
    if f.t=="DShot deadband" then f.data.value=50;edited.d=true end
    if f.t=="Arming threshold" then f.data.value=30;edited.a=true end
end
assert(edited.m and edited.t and edited.b and edited.s and edited.d and edited.a and edited.h and edited.x and edited.z)
page:write();assert(lastSave and lastSave[1],lastSave and lastSave[2])
assert(committed and #lastCommit==101 and lastCommit[3]==4)
api.read(g,function(v)
    assert(v[ix.hold3d_braking_accel_min]==250 and v[ix.hold3d_braking_time_ms]==1250 and v[ix.hold3d_braking_accel_max]==1200 and v[ix.hold3d_slew_accel]==250 and v[ix.hold3d_hover_pitch]==55)
end,function() error("native read failed") end)
api.read(api.groups[3],function(v) assert(v[1]==50 and v[2]==30) end,function() error("throttle read failed") end)
api.read(h,function(r) assert(r[8]==67) end,function() error("horizontal read failed") end)
api.read(v,function(r) assert(r[8]==42) end,function() error("vertical read failed") end)
print("UP4 native round-trip, validation, page save and throttle readback passed")
