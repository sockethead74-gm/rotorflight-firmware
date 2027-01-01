-- v0.16 transport unit test: directional ownership, backpressure, simultaneous traffic,
-- signed payloads, sequence wrap, torn-header detection, independent restart.
-- EdgeTX 2.12.6 has 32-bit integers and float32 division. Round float
-- arguments to floor as its VM would; preserve exact integer arguments.
local nativeFloor=math.floor
math.floor=function(x)
  if math.type(x)=="float" then x=string.unpack("f",string.pack("f",x)) end
  return nativeFloor(x)
end
local slots,owner={},nil
local torn=false
getShmVar=function(i)
  assert(i>=1 and i<=16)
  if torn and i==4 then slots[1]=0;torn=false end
  return slots[i] or 0
end
setShmVar=function(i,v)
  assert(i>=1 and i<=16 and i==math.floor(i) and type(v)=="number" and v==math.floor(v))
  assert(v>=-2147483648 and v<=2147483647)
  assert(owner==1 and i<=8 or owner==9 and i>=9,"write outside own half")
  slots[i]=v
end
local M=dofile("tools/gps-hold-lua/SCRIPTS/RF2/gpsMailbox.lua")
owner=1;local a=M.new(1)
owner=9;local b=M.new(9)
local aa,bb={},{}
local function ap() owner=1;a:poll(function(k,p) aa[#aa+1]={k,p} end) end
local function bp() owner=9;b:poll(function(k,p) bb[#bb+1]={k,p} end) end
ap();bp();ap()
owner=1;assert(a:send(M.DIMS,{1,2,3,4,-100,500,1000}));assert(not a:send(M.STATUS,{99}))
owner=9;assert(b:send(M.CONSUMED,{123,400000000,-830000000,-100,9,1000,0}));assert(not b:send(M.HEARTBEAT,{99}))
ap();bp();ap();bp()
assert(#aa==1 and #bb==1 and aa[1][2][3]==-830000000 and bb[1][2][5]==-100)
assert(not a.busy and not b.busy)
for i=1,260 do
 owner=1;assert(a:send(M.STATUS,{i}));bp();ap()
 assert(not a.busy and bb[#bb][2][1]==i)
end
owner=1;assert(a:send(M.WAYPOINT,{4,5,6,7,8}))
local last=slots[1];local n=#bb;torn=true;bp();assert(#bb==n)
slots[1]=last;bp();ap();assert(#bb==n+1)
-- B restarted with a pending A publication. A discards previous session's
-- outstanding payload on seeing new peer; new payload can be sent reliably.
owner=1;assert(a:send(M.STATUS,{777}))
owner=9;b=M.new(9)
ap();bp();ap()
assert(not a.busy)
owner=1;assert(a:send(M.STATUS,{888}));bp();ap()
assert(bb[#bb][2][1]==888 and not a.busy)
math.floor=nativeFloor
print("v0.16a float32-sensitive mailbox ownership, backpressure, full signed words, simultaneous ACK, wrap, torn read and restart PASS")
