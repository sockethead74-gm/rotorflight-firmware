-- Mock CRSF transport, real RF2 decoder and GPSLive map/ACK; no FC hardware.
local now,shm,rx,tx=1000,{},{},{}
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
crossfireTelemetryPush=function(cmd,a) if cmd then tx[#tx+1]=a end;return true end
local drawCount=0
lcd=setmetatable({RGB=function(r,g,b)return r*65536+g*256+b end,drawLine=function(...)drawCount=drawCount+1 end},{__index=function()return function()end end})
local sensors={
 [0x1202]={"ARM",0,0,function(a,i)return a[i],i+1 end},
 [0x12F0]={"GPST",0,0,function(a,i)return a[i]*256+a[i+1],i+2 end}
}
local bridge=assert(loadfile("tools/gps-hold-lua/SCRIPTS/RF2/rf2tlm.lua"))(sensors)
local widget=dofile("tools/gpslive/main.lua")
local w=widget.create({w=800,h=480},{Debug=0})
local fid=0
local function tick() now=now+11;shm[13]=now+1;bridge.run() end
local function frame(arm,mode,dirty)
 fid=(fid+1)%256
 local s=16384+16*16+mode+(dirty and 1024 or 0)
 rx[#rx+1]={0x88,{0,0,fid,0x12,0x02,arm,0x12,0xF0,s//256,s%256}}
 tick()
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
local function lastCommand() local a=tx[#tx];assert(a);return a[5]+256*a[6] end
frame(0,0,false)
assert(lastCommand()==0x4F0C,"box request")
response(0x4F0C,{30,0,40,0,50,0,10,0,246,255,100,0})
assert(lastCommand()==0x4F0E,"home request")
local home=payload(400000000,-830000000);home[9]=0;home[10]=0
response(0x4F0E,home)
assert(shm[3]==3 and shm[4]==30+40*512+50*262144)
frame(1,6,true)
assert(lastCommand()==0x4F0F,"waypoint GET")
local target=payload(123,400001000,-830000000,1500)
response(0x4F0F,target)
assert(shm[3]==7 and shm[9]==123)
local before=#tx;tick();assert(#tx==before,"no ACK until target rendered")
widget.refresh(w)
assert(drawCount>0 and w.model.targetForward>10 and w.model.boxDims.left==30 and w.model.boxDims.floor==-10)
assert(shm[9]==-123,"widget consumes exact target")
tick();assert(lastCommand()==0x4F10,"waypoint ACK")
for _=1,4 do tick()end
response(0x4F10,{})
frame(1,5,false)
widget.refresh(w);assert(w.model.targetForward>10)
frame(1,3,false)
widget.refresh(w);assert(w.model.targetForward==nil and shm[3]==3)
frame(1,6,true);assert(lastCommand()==0x4F0F)
response(0x4F0F,payload(124,400002000,-830000000,1500))
assert(shm[9]==124,"fresh arm requires fresh target")
frame(1,0,false);assert(shm[3]==3,"cancel removes preview")
print("v0.15 real RF2/GPSLive mocked target preview, ACK gate, new target and clear PASS")
