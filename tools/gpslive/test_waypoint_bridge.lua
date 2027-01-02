-- Mock CRSF transport, real RF2 decoder and GPSLive map/ACK; no FC hardware.
local now,shm,rx,tx=1000,{},{},{}
local starts={}
loadScript=function(path) assert(path=="/SCRIPTS/RF2/gpsMailbox.lua");return assert(loadfile("tools/gps-hold-lua/SCRIPTS/RF2/gpsMailbox.lua")) end
local values={GPS={lat=40.0,lon=-83.0},Sats=10,Hdg=0,Alt=10,GSpd=0}
BOOL=1;UNIT_RAW=0;SOLID=0;DOTTED=1
getTime=function() return now end
getRSSI=function() return 100 end
getShmVar=function(i) assert(i>=1 and i<=16);return shm[i] or 0 end
setShmVar=function(i,v) assert(i>=1 and i<=16);shm[i]=v end
getFieldInfo=function(n) if values[n]~=nil then return {id=n} end end
getSourceValue=function(n) return values[n],values[n]~=nil,true end
setTelemetryValue=function(_,_,_,value,_,_,name) values[name]=value end
bit32={lshift=function(a,b)return a<<b end,band=function(a,b)return a&b end,bxor=function(a,b)return a~b end}
crossfireTelemetryPop=function() local p=table.remove(rx,1);if p then return p[1],p[2] end end
crossfireTelemetryPush=function(cmd,a) if cmd then tx[#tx+1]=a;if a[3]%32>=16 then starts[#starts+1]=a[5]+256*a[6] end end;return true end
local drawCount=0
lcd=setmetatable({RGB=function(r,g,b)return r*65536+g*256+b end,drawLine=function(...)drawCount=drawCount+1 end},{__index=function()return function()end end})
local sensors={
 [0x1202]={"ARM",0,0,function(a,i)return a[i],i+1 end},
 [0x12F0]={"GPST",0,0,function(a,i)local n=a[i]*256+a[i+1];return n>=32768 and n-65536 or n,i+2 end}
}
local bridge=assert(loadfile("tools/gps-hold-lua/SCRIPTS/RF2/rf2tlm.lua"))(sensors)
local widget=dofile("tools/gpslive/main.lua")
local w=widget.create({w=800,h=480},{Debug=1})
local fid,arm,mode,boxStatus,outside=0,0,0,40,false
local function tick()
 now=now+11
 fid=(fid+1)%256
 local s=boxStatus*16+mode+(outside and 32768 or 0)
 rx[#rx+1]={0x88,{0,0,fid,0x12,0x02,arm,0x12,0xF0,s//256,s%256}}
 bridge.run();widget.refresh(w)
end
local function pump(n) for _=1,n do tick() end end
local function waitCommand(cmd)
 for _=1,16 do if starts[#starts]==cmd then return end;tick() end
 error(string.format("expected command %x, last %s",cmd,tostring(starts[#starts])))
end
local function bytes4(n) return {n&255,(n>>8)&255,(n>>16)&255,(n>>24)&255} end
local function payload(...)
 local t={};for _,n in ipairs({...}) do for _,b in ipairs(bytes4(n)) do t[#t+1]=b end end;return t
end
local function response(cmd,a)
 local d={0xEA,0xC8,0x50,0,cmd%256,cmd//256,#a,0}
 for _,b in ipairs(a)do d[#d+1]=b end
 rx[#rx+1]={0x7B,d};tick()
end
waitCommand(0x4F0C)
response(0x4F0C,{30,0,40,0,50,0,10,0,246,255,100,0})
waitCommand(0x4F0D);pump(4)
response(0x4F0D,{})
boxStatus=32;pump(4)
assert(not w.boxHome,"no independent radio home capture before first arm")
arm,boxStatus=1,56
waitCommand(0x4F0E)
local home=payload(400000000,-830000000);home[9]=0;home[10]=0
response(0x4F0E,home);pump(5)
assert(w.boxDims.left==30 and w.boxDims.floor==-10 and w.boxHome.lat==40)
waitCommand(0x4F0D);pump(4);response(0x4F0D,{})
boxStatus=16;pump(3)
arm,mode,outside=1,7,true
waitCommand(0x4F0F)
response(0x4F0F,payload(123,400001003,-830000007,1501));pump(5)
assert(w.waypoint and w.waypoint.id==123 and w.waypoint.lat==400001003 and w.waypoint.lon==-830000007 and w.waypoint.alt==1501 and w.model.waypointAck==false)
local before=#starts
pump(5);assert(#starts==before,"no MSP ACK while diagnostic only")
widget.update(w,{Debug=0});pump(3)
assert(drawCount>0 and w.model.targetForward>10 and w.model.boxDims.left==30)
waitCommand(0x4F10);pump(4)
response(0x4F10,{})
mode,outside=6,false;pump(3);assert(w.model.waypointAck==true and w.model.targetForward>10)
mode=5;pump(2);assert(w.model.targetForward>10 and w.model.waypointAck==true)
mode=3;pump(4);assert(w.model.targetForward==nil and w.model.waypointAck==nil)
widget.update(w,{Debug=1});mode,outside=7,true
waitCommand(0x4F0F)
response(0x4F0F,payload(124,400002003,-830000009,1503));pump(4)
assert(w.waypoint and w.waypoint.id==124,"fresh target")
-- Restart only widget: decoder must replay cached datasets; no FC repoll.
w=widget.create({w=800,h=480},{Debug=1});pump(10)
assert(w.boxDims and w.boxHome and w.waypoint and w.waypoint.id==124)
before=#starts;pump(4);assert(#starts==before,"restart while debug must not ACK")
mode,outside=0,false;pump(5);assert(w.model.targetForward==nil and w.model.waypointAck==nil)
arm=0;pump(4);assert(w.boxHome,"home preserved across disarm")
-- Verify all eight diagnostic nibbles, including a negative signed word
-- whose low bits are lost if decoded using float32 division.
local function uv(fn,name)
 for i=1,100 do local key,value=debug.getupvalue(fn,i);if key==name then return value elseif not key then break end end
 error("missing upvalue "..name)
end
local packCounts=uv(uv(bridge.run,"service"),"packedCounts")
local counters=uv(packCounts,"counts")
for i=1,8 do counters[i]=i+2 end
assert(packCounts()==0xA9876543-0x100000000)
w.dbg.packedCounts=packCounts()
widget.update(w,{Debug=1})
widget.refresh(w)
assert(w.dbg.boxReq==3 and w.dbg.homeReq==4 and w.dbg.ackReq==5 and w.dbg.txFrames==6 and
       w.dbg.rxFrames==7 and w.dbg.responses==8 and w.dbg.timeouts==9 and w.dbg.errors==10)
print("v0.16a signed diagnostic counter nibbles PASS")
print("v0.19a RF2/GPSLive first-arm and split mailbox, real mock MSP target preview, ACK gate, restart and clear PASS")
