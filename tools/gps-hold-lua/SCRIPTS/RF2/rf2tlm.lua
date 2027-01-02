-- Rotorflight RF2 custom telemetry decoder, with GPSLive v0.19a MSP mailbox.
-- Based on Rotorflight/rotorflight-lua-scripts rf2tlm.lua (GPL-3.0).
-- The decoder is the sole CRSF FIFO consumer during normal background operation.
local RFSensors = ...
local floor, abs = math.floor, math.abs
local function decU8(data,pos) return data[pos],pos+1 end
local function decU16(data,pos) return bit32.lshift(data[pos],8)+data[pos+1],pos+2 end
local function bit(v,n) return floor(v/2^n)%2==1 end
local function u16(a,i) return a[i]+256*a[i+1] end
local function s16(a,i) local x=u16(a,i);return x>=32768 and x-65536 or x end
local function s32(a,i) return u16(a,i)+65536*s16(a,i+2) end

-- Two independent eight-word mailboxes; only RF2 owns slots 1..8.
local loadMailbox=loadScript and loadScript("/SCRIPTS/RF2/gpsMailbox.lua")
local MB=loadMailbox and loadMailbox()
local bus=MB and MB.new(1)
local GETBOX,ACKBOX,GETHOME=0x4F0C,0x4F0D,0x4F0E
local GETWP,ACKWP=0x4F0F,0x4F10
local bridgeOK=bus~=nil
local mask=0
local arm,armTime,armedAt,status,statusTime,lastDirty,ref,lastRef
local pending,seq,wasForeground=nil,0,false
local retryAt={box=0,home=0,ack=0,wp=0}
local wpMode,wpPayload,wpId
local boxFetchedForDirty=false
local boxPayload=nil
local TIMEOUT_MS,RETRY_MS=500,300
local counts={0,0,0,0,0,0,0,0}
local dims,home,wp,consumed,widgetHeartbeat
local token,diag,lastStatus=0,0,0
local news={dims=true,home=true,wp=true}
local function publishMask(v) mask=v end
local function clearDims() if bit(mask,0) then publishMask(mask-1) end;dims=nil;news.dims=true end
local function clearHome() if bit(mask,1) then publishMask(mask-2) end;home=nil;news.home=true end
local function clearWP()
    if wpPayload or bit(mask,2) then
        if bit(mask,2) then publishMask(mask-4) end
        wp=nil;consumed=nil;news.wp=true
    end
    wpPayload,wpId=nil,nil
    if pending and (pending.cmd==GETWP or pending.cmd==ACKWP) then pending=nil end
end
local function retryKey(cmd)
    return cmd==GETBOX and "box" or cmd==GETHOME and "home" or cmd==ACKBOX and "ack" or "wp"
end
local function diagnostic(v) diag=v end
local function packedCounts()
    local n=0
    for i=1,8 do n=n | (math.min(15,counts[i]) << (4*(i-1))) end
    -- EdgeTX native integers are already signed 32-bit. Normalize the
    -- same word on desktop Lua, where the integer can be 64-bit.
    if n>0x7fffffff then n=n-0x100000000 end
    return n
end
local function bump(i) counts[i]=math.min(15,counts[i]+1) end
local function resetLink()
    arm,armTime,armedAt,status,statusTime,lastDirty,ref,lastRef=nil,nil,nil,nil,nil,nil,nil,nil
    pending=nil;wasForeground=false;boxPayload=nil;boxFetchedForDirty=false
    retryAt.box,retryAt.home,retryAt.ack=0,0,0
    wpMode,wpPayload,wpId=nil,nil,nil;retryAt.wp=0
    publishMask(0);dims,home,wp,consumed,widgetHeartbeat=nil,nil,nil,nil,nil
    news={dims=true,home=true,wp=true};lastStatus=0;diagnostic(0)
end
local function observe(sid,val,t)
    if not bridgeOK then return end
    if sid==0x1202 and type(val)=="number" and val>=0 and val<=255 then
        local a=bit(val,0)
        if arm==false and a then
            armedAt=t;retryAt.home=0;retryAt.ack=0
        elseif arm==true and not a then
            clearWP();retryAt.wp=0
            retryAt.box=0;retryAt.home=0;retryAt.ack=0
        end
        arm=a;armTime=t
    elseif sid==0x12F0 then
        local word=type(val)=="number" and val==floor(val) and val>=-32768 and val<=32767 and
            (val<0 and val+65536 or val) or nil
        if word==nil or (word&0x7c00)~=0 or (word&15)>8 or ((word>>4)&7)>4 or
            ((word&15)==0 and (word&0x8000)~=0) then
            if status~=nil then resetLink() end
            return
        end
        status=(word>>4)&63;statusTime=t
        local mode=word&15
        if mode~=5 and mode~=6 and mode~=7 then clearWP();retryAt.wp=0
        elseif mode==7 and wpMode~=7 then clearWP();retryAt.wp=0 end
        wpMode=mode
        local dirty=bit(status,3)
        if dirty and lastDirty~=true then
            -- A dirty transition while disarmed may be a box edit, so refresh
            -- dimensions. If it occurs on the arm edge, retain the previously
            -- fetched dimensions: this is the newly captured home snapshot.
            boxFetchedForDirty=(arm==true and bit(mask,0))
            retryAt.box=0;retryAt.ack=0
        elseif not dirty and lastDirty==true then
            boxFetchedForDirty=false
        end
        lastDirty=dirty
        local newRef=bit(status,4)
        if newRef and lastRef~=true then
            clearHome();retryAt.home=0;retryAt.ack=0
        end
        -- Do not erase a verified mailbox home merely because the status bit
        -- briefly drops during disarm/telemetry transitions. New epoch resets it.
        ref=newRef;lastRef=newRef
    end
end
local function age(t,stamp) return stamp and t>=stamp and t-stamp or math.huge end
local function allowed(cmd,t)
    if age(t,armTime)>350 or age(t,statusTime)>150 or arm==nil or status==nil then return false end
    if cmd==GETWP or cmd==ACKWP then return arm==true and wpMode==7 end
    if cmd==GETBOX then return arm==false end
    if cmd==GETHOME then
        if not ref then return false end
        if not arm then return true end
        -- Sample the FC's short pre-spool permission only when starting the
        -- read. The response may legitimately arrive after that window closes.
        return bit(status,5) and armedAt~=nil and age(t,armedAt)<500
            and statusTime>=armedAt and age(t,statusTime)<=30
    end
    if cmd==ACKBOX then
        if not bit(status,3) or not bit(mask,0) or not boxPayload then return false end
        if ref and not bit(mask,1) then return false end
        return arm==false or (ref and bit(mask,1))
    end
    return false
end
local function begin(cmd,payload,t)
    if not allowed(cmd,t) then return false end
    local b={0,cmd%256,floor(cmd/256),#payload,0}
    for i=1,#payload do b[#b+1]=payload[i] end
    local crc=0
    for i=1,#b do crc=bit32.bxor(crc,b[i]) end
    b[#b+1]=crc
    pending={cmd=cmd,b=b,pos=1,start=t,authorized=true,rx=nil}
    diagnostic(1)
    if cmd==GETBOX then bump(1)
    elseif cmd==GETHOME then bump(2)
    elseif cmd==ACKBOX then bump(3) end
    return true
end
local function fail(code,t)
    local p=pending
    pending=nil
    diagnostic(code)
    bump(code==4 and 7 or 8)
    if p then
        if p.cmd==ACKWP then clearWP() end
        local key=retryKey(p.cmd)
        retryAt[key]=(t or getTime())+RETRY_MS
    end
end
local function send(t)
    local p=pending
    if not p then return end
    if p.cmd==GETBOX and arm~=false then fail(2,t);return end
    if (p.cmd==GETWP or p.cmd==ACKWP) and (arm~=true or wpMode~=7) then pending=nil;return end
    if age(t,p.start)>TIMEOUT_MS then fail(4,t);return end
    if p.pos>#p.b or not crossfireTelemetryPush() then return end
    local f={0xC8,0xEA,0x40+seq+(p.pos==1 and 16 or 0)}
    for k=p.pos,math.min(p.pos+6,#p.b) do f[#f+1]=p.b[k] end
    if crossfireTelemetryPush(0x7C,f) then
        p.pos=p.pos+7;seq=(seq+1)%16;bump(4)
    end
end
local function canAck()
    if not bit(status or 0,3) or not bit(mask,0) or not boxPayload or news.dims or (bus.busy and bus.kind==MB.DIMS) then return false end
    -- Before the first home capture, acknowledge box configuration while
    -- disarmed. Once a home exists, require both mailbox datasets.
    if ref then return bit(mask,1) and not news.home and not (bus.busy and bus.kind==MB.HOME) end
    return arm==false
end
local function complete(p,t)
    local a=p.rx
    pending=nil
    if p.cmd==GETBOX and #a==12 then
        local l,r,f,b,lo,hi=u16(a,1),u16(a,3),u16(a,5),u16(a,7),s16(a,9),s16(a,11)
        if l<=500 and r<=500 and f<=500 and b<=500 and l+r>0 and f+b>0 and lo>=-100 and hi>0 and hi<=500 and lo<hi then
            clearDims()
            dims={l,r,f,b,lo,hi};news.dims=true
            publishMask(mask+1);boxPayload=a;boxFetchedForDirty=true
            bump(6);diagnostic(0)
            retryAt.box=t+1000;retryAt.ack=0
            return
        end
    elseif p.cmd==GETWP and #a==16 and wpMode==7 and arm==true then
        local id,lat,lon,alt=s32(a,1),s32(a,5),s32(a,9),s32(a,13)
        if id>0 and abs(lat)<=900000000 and abs(lon)<=1800000000 then
            clearWP()
            token=token%2147483646+1;wp={id,lat,lon,alt,token};news.wp=true
            wpPayload=a;wpId=id;publishMask(mask+4);retryAt.wp=t
            bump(6);diagnostic(0);return
        end
    elseif p.cmd==ACKWP and #a==0 then
        bump(6);diagnostic(0);retryAt.wp=t+1000;return
    elseif p.cmd==ACKBOX and #a==0 then
        bump(6);diagnostic(0);retryAt.ack=t+1000;return
    elseif p.cmd==GETHOME and #a==10 then
        local lat,lon,hd=s32(a,1),s32(a,5),u16(a,9)
        if abs(lat)<=900000000 and abs(lon)<=1800000000 and hd<36000 then
            clearHome();home={lat,lon,hd};news.home=true
            publishMask(mask+2);bump(6);diagnostic(0);retryAt.home=t+1000;retryAt.ack=0
            return
        end
    end
    diagnostic(3);bump(8)
    if p.cmd==ACKWP then clearWP() end
    local key=retryKey(p.cmd)
    retryAt[key]=t+RETRY_MS
end
local function reply(a,t)
    local p=pending
    if not bridgeOK or not p or p.pos<=#p.b or type(a)~="table" or #a<3 or a[1]~=0xEA or a[2]~=0xC8 then return end
    bump(5)
    local st=a[3]
    if bit(st,4) then
        if #a<8 or floor(st/32)%4~=2 or u16(a,5)~=p.cmd then return end
        if bit(st,7) then fail(3,t);return end
        p.rx={};p.size=u16(a,7);p.remote=st%16
        if p.size>(p.cmd==GETWP and 16 or 12) then fail(3,t);return end
        for i=9,math.min(#a,8+p.size) do p.rx[#p.rx+1]=a[i] end
    elseif p.rx and st%16==(p.remote+1)%16 then
        p.remote=st%16
        for i=4,math.min(#a,3+p.size-#p.rx) do p.rx[#p.rx+1]=a[i] end
    else return end
    if p.rx and #p.rx==p.size then complete(p,t) end
end
local function service(t)
    if not bridgeOK then return end
    bus:poll(function(kind,p)
        if kind==MB.HEARTBEAT then widgetHeartbeat=p[1]
        elseif kind==MB.CONSUMED and wp and wpMode==7 and arm==true and
            age(t,p[6]-1)<=50 and p[1]==wp[1] and p[2]==wp[2] and p[3]==wp[3] and
            p[4]==wp[4] and p[5]==wp[5] then
            consumed=p[5];widgetHeartbeat=p[6]
        end
    end,function()
        widgetHeartbeat,consumed=nil,nil
        news={dims=true,home=true,wp=true};lastStatus=0
    end)
    local foreground=widgetHeartbeat and widgetHeartbeat>0 and age(t,widgetHeartbeat-1)<=50
    if (armTime and age(t,armTime)>350) or (statusTime and age(t,statusTime)>150) or (getRSSI and getRSSI()==0) then
        if status~=nil or arm~=nil then resetLink() end
        return
    end
    if not armTime or not statusTime then return end
    -- Snapshots use full words; 7th word carries a timestamp or validity.
    -- Publish ordered latest caches, preserving in-flight payload until its transport ACK.
    if not bus.busy and news.wp then
        local p=wp and {wp[1],wp[2],wp[3],wp[4],wp[5],t+1} or {0,0,0,0,0,t+1}
        if bus:send(MB.WAYPOINT,p) then news.wp=false end
    elseif not bus.busy and news.dims then
        local p=dims and {dims[1],dims[2],dims[3],dims[4],dims[5],dims[6],t+1} or {0,0,0,0,0,0,t+1}
        if bus:send(MB.DIMS,p) then news.dims=false end
    elseif not bus.busy and news.home then
        local p=home and {home[1],home[2],home[3],t+1,1} or {0,0,0,t+1,0}
        if bus:send(MB.HOME,p) then news.home=false end
    elseif not bus.busy and (t<lastStatus or t-lastStatus>=20 or lastStatus==0) then
        if bus:send(MB.STATUS,{mask,diag,packedCounts(),t+1}) then lastStatus=t end
    end
    if not foreground then pending=nil;wasForeground=false;return end
    wasForeground=true
    if pending then send(t);return end
    if arm==false and (not bit(mask,0) or (bit(status,3) and not boxFetchedForDirty)) and t>=retryAt.box then
        if begin(GETBOX,{},t) then send(t) end
        return
    end
    if ref and not bit(mask,1) and t>=retryAt.home and allowed(GETHOME,t) then
        if begin(GETHOME,{},t) then send(t) end
        return
    end
    if canAck() and t>=retryAt.ack and allowed(ACKBOX,t) then
        if begin(ACKBOX,boxPayload,t) then send(t);return end
    end
    if wpMode==7 and t>=retryAt.wp and allowed(GETWP,t) then
        if not wpPayload then
            if begin(GETWP,{},t) then send(t) end
        elseif wp and consumed==wp[5] then
            if begin(ACKWP,wpPayload,t) then send(t) end
        end
    end
end
-- Original RF2 custom telemetry behavior, with a side path for matching MSP replies.
local telemetryFrameId,telemetryFrameSkip,telemetryFrameCount=0,0,0
local function crossfirePop()
    local command,data=crossfireTelemetryPop()
    if not command or not data then return false end
    if command==0x88 then
        local fid,sid,val
        local ptr=3
        fid,ptr=decU8(data,ptr)
        local delta=bit32.band(fid-telemetryFrameId,0xFF)
        if delta>1 then telemetryFrameSkip=telemetryFrameSkip+1 end
        telemetryFrameId=fid;telemetryFrameCount=telemetryFrameCount+1
        while ptr<#data do
            sid,ptr=decU16(data,ptr)
            local sensor=RFSensors[sid]
            if sensor then
                val,ptr=(sensor[4])(data,ptr)
                if val then
                    setTelemetryValue(sid,0,0,val,sensor[2],sensor[3],sensor[1])
                    observe(sid,val,getTime())
                end
            else break end
        end
        setTelemetryValue(0xEE01,0,0,telemetryFrameCount,UNIT_RAW,0,"*Cnt")
        setTelemetryValue(0xEE02,0,0,telemetryFrameSkip,UNIT_RAW,0,"*Skp")
    elseif command==0x7B then
        reply(data,getTime())
    end
    return true
end
local function run()
    -- Drain queued ARM/GPST updates before deciding whether a request is legal.
    while crossfirePop() do end
    service(getTime())
end
return {run=run}
