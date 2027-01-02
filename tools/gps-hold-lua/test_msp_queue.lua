-- v0.18a finite save/retry: bounded when the link never answers, normal reply unaffected.
local now,sent,reply=0,0,nil
local function send() sent=sent+1;return false end
local function poll() if reply then local r=reply;reply=nil;return r[1],r[2],r[3] end end
rf2={call=function(f,...) return f(...) end,clock=function() return now end,print=function() end,runningInSimulator=false,
    executeScript=function() return send,function() return false end,poll,function() end end}
local q=dofile("tools/gps-hold-lua/SCRIPTS/RF2/MSP/mspQueue.lua")
if q.new then q=q.new() end
local failed,ok=0,0
local function add() q:add({command=1,payload={},maxRetries=3,processReply=function() ok=ok+1 end,errorHandler=function() failed=failed+1 end}) end
add();for _=1,400 do now=now+.05;q:processQueue() end
assert(failed==1 and sent==4 and ok==0,"retries must be finite")
add();now=now+.05;q:processQueue();reply={1,{},nil};now=now+.05;q:processQueue()
assert(ok==1 and failed==1)
print("MSP queue finite retry and normal reply PASS")
