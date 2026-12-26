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
assert(#g.fields==26)
local values={}
for i,k in ipairs(api.groups) do values[i]=api.defaults(k) end
local ix={}
for i,f in ipairs(g.fields) do ix[f.key]=i end
assert(values[4][ix.hold3d_braking_accel]==1000)
assert(values[4][ix.hold3d_slew_accel]==300)
assert(values[4][ix.hold3d_baro_drift_tau_s]==0)
assert(values[4][ix.hold3d_active]==0)
local encoded=assert(api.encode(g,values[4]))
assert(#encoded==51)
local decoded=assert(api.decode(g,encoded))
for i,v in ipairs(values[4]) do assert(decoded[i]==v) end
local bad=api.defaults(g)
bad[ix.hold3d_align_collective_full_deg]=45
assert(not api.encode(g,bad))
bad=api.defaults(g);bad[ix.hold3d_braking_accel]=2001;assert(not api.encode(g,bad))
bad=api.defaults(g);bad[ix.hold3d_min_pitch]=-40;assert(not api.encode(g,bad))
local page=dofile(root.."/PAGES/hold3d.lua")
page:read();assert(not page.readOnly)
local edited={}
for _,f in ipairs(page.fields) do
    if f.t=="Braking accel" then f.data.value=1200;edited.b=true end
    if f.t=="Slew accel" then f.data.value=250;edited.s=true end
    if f.t=="DShot deadband" then f.data.value=50;edited.d=true end
    if f.t=="Arming threshold" then f.data.value=30;edited.a=true end
end
assert(edited.b and edited.s and edited.d and edited.a)
page:write();assert(lastSave and lastSave[1],lastSave and lastSave[2])
assert(committed and #lastCommit==103 and lastCommit[3]==3)
api.read(g,function(v)
    assert(v[ix.hold3d_braking_accel]==1200 and v[ix.hold3d_slew_accel]==250)
end,function() error("native read failed") end)
api.read(api.groups[3],function(v) assert(v[1]==50 and v[2]==30) end,function() error("throttle read failed") end)
print("UP3 native round-trip, validation, page save and throttle readback passed")
