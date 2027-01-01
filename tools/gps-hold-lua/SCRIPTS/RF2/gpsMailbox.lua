-- GPL-3.0-or-later. v0.16 two directional stop-and-wait mailboxes.
-- Each own half: header + seven signed int32 payload words.
-- Header: type[0:3], seq[4:11], ack[12:19], epoch[20:24],
-- peer epoch[25:29], marker[30]. Type 0 = no committed payload.
-- ACK fields can change while a payload is outstanding; peer never writes
-- our half. A session restart discards the previous session's outstanding data.
local floor=math.floor
local MARK=1073741824
local M={STATUS=1,DIMS=2,HOME=3,WAYPOINT=4,HEARTBEAT=5,CONSUMED=6}
local function decode(h)
  if type(h)~="number" or h<MARK or h>=2147483648 or h~=floor(h) then return nil end
  return h%16,floor(h/16)%256,floor(h/4096)%256,floor(h/1048576)%32,floor(h/33554432)%32
end
function M.new(base)
  if type(getShmVar)~="function" or type(setShmVar)~="function" then return nil end
  local peer=base==1 and 9 or 1
  local b={epoch=0,peer=0,seq=0,ack=0,kind=0,busy=false}
  local function header()
    setShmVar(base,MARK+b.kind+b.seq*16+b.ack*4096+b.epoch*1048576+b.peer*33554432)
  end
  function b:reset()
    local _,_,_,old=decode(getShmVar(base))
    self.epoch=(old or self.epoch)%31+1
    self.seq,self.ack,self.kind,self.busy=0,0,0,false
    self.peer=0
    header()
  end
  function b:poll(receive,restart)
    local h=getShmVar(peer)
    local kind,seq,ack,epoch,seen=decode(h)
    if not kind or epoch==0 then return end
    if epoch~=self.peer then
      self.peer=epoch;self.ack=0;self.kind=0;self.busy=false
      header()
      if restart then restart() end
    end
    if seen~=self.epoch then return end
    if self.busy and ack==self.seq then self.busy=false end
    if kind==0 or seq==0 or seq==self.ack then return end
    local p={}
    for j=1,7 do p[j]=getShmVar(peer+j) end
    if getShmVar(peer)~=h then return end
    if receive then receive(kind,p) end
    self.ack=seq;header()
  end
  function b:send(kind,p)
    if self.peer==0 or self.busy then return false end
    self.kind=0;header()
    for j=1,7 do setShmVar(base+j,p[j] or 0) end
    self.seq=self.seq%255+1;self.kind=kind;self.busy=true;header()
    return true
  end
  b:reset()
  return b
end
return M
