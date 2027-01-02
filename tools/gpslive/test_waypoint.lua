-- v0.19a widget: signed packed state, waypoint pending and voice regression.
BOOL=1
local now=0
local values={ARM=1,GPST=48*16+3}
local voices={}
getTime=function() return now end
getFieldInfo=function(name) if values[name]~=nil then return {id=name} end end
getSourceValue=function(id) return values[id],values[id]~=nil,true end
playFile=function(path) voices[#voices+1]=path end
local widget=dofile("tools/gpslive/main.lua")
local w=widget.create({w=800,h=480},{Debug=0})
local function sample(mode,box,arm,outside)
  now=now+70
  values.ARM=arm or 1
  values.GPST=box*16+mode-(outside and 32768 or 0)
  widget.background(w)
end
sample(3,48);assert(w.model.mode==3 and #voices==0)
sample(7,48,nil,true);assert(w.model.mode==7 and w.model.waypointAck==false and w.model.inside==false)
assert(#voices==0)
sample(6,48);assert(w.model.mode==6 and w.model.waypointAck==true)
assert(voices[#voices]:match("waypointarmed%.wav$"))
sample(5,48);assert(w.model.mode==5 and w.model.boxStatus==48)
assert(voices[#voices]:match("waypoint%.wav$"))
local n=#voices
sample(5,48,nil,true);assert(w.model.mode==5 and w.model.inside==false and #voices==n)
sample(3,48);assert(w.model.mode==3 and voices[#voices]:match("hold%.wav$"))
sample(5,48);sample(0,48);assert(w.model.mode==0 and voices[#voices]:match("off%.wav$"))
sample(5,48,0);assert(w.model.mode==0)
sample(0,4,1);assert(w.model.boxStatus%8==4)
widget.update(w,{Debug=1});assert(w.debugMode);widget.update(w,{Debug=0});assert(not w.debugMode)
print("v0.19a signed GPST, pending/armed, voice, Box state PASS")
