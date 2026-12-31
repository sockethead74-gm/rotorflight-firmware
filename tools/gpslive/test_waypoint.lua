-- Actual v0.14 widget, focused packed mode/voice test.
BOOL=1
local now=0
local values={ARM=1,GPST=16384+48*16+3+8}
local voices={}
getTime=function() return now end
getFieldInfo=function(name) if values[name]~=nil then return {id=name} end end
getSourceValue=function(id) return values[id],values[id]~=nil,true end
playFile=function(path) voices[#voices+1]=path end
local widget=dofile("tools/gpslive/main.lua")
local w=widget.create({w=800,h=480},{Debug=0})
local function sample(mode,box,arm)
  now=now+70
  values.ARM=arm or 1
  values.GPST=16384+box*16+mode
  widget.background(w)
end
sample(11,48);assert(w.model.mode==3 and #voices==0)
sample(13,48);assert(w.model.mode==5 and w.model.boxStatus==48)
assert(voices[#voices]:match("waypoint%.wav$"))
local n=#voices
sample(5,48);assert(w.model.mode==5 and #voices==n)
sample(11,48);assert(w.model.mode==3 and voices[#voices]:match("hold%.wav$"))
sample(13,48);sample(0,48);assert(w.model.mode==0 and voices[#voices]:match("off%.wav$"))
sample(13,48,0);assert(w.model.mode==0)
widget.update(w,{Debug=1}); assert(w.debugMode);widget.update(w,{Debug=0});assert(not w.debugMode)
print("v0.14 waypoint packed telemetry and voice transitions PASS")
