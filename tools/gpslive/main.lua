-- GPSLive v0.6 | Read-only Rotorflight telemetry for EdgeTX 2.12.6
-- GPSLive: event-driven MSP config and captured home; no periodic polling.
local NAME = "GPSLive"
local DIR = "/WIDGETS/GPSLive/voice/"
local STATES = {[0]="OFF","ALIGN","BRAKE","POSITION HOLD","SLEW"}
local SOUNDS = {[0]="off","align","brake","hold","slew"}
local pi, sin, cos, sqrt, floor, abs = math.pi, math.sin, math.cos, math.sqrt, math.floor, math.abs
local rad = pi / 180
local function round(x) return floor(x + 0.5) end
local function clamp(x,a,b) return math.max(a,math.min(b,x)) end
local function atan2(y,x)
  if math.atan2 then return math.atan2(y,x) end
  if x>0 then return math.atan(y/x) end
  if x<0 then return math.atan(y/x)+(y>=0 and pi or -pi) end
  return y>0 and pi/2 or (y<0 and -pi/2 or 0)
end
local col
local ticks={}
for k=0,23 do
  ticks[k+1]={sin(k*15*rad),-cos(k*15*rad), k%2==0}
end
local function palette()
  if col then return end
  local function rgb(r,g,b) return lcd.RGB(r,g,b) end
  col={bg=rgb(16,24,32), panel=rgb(23,38,48), grid=rgb(28,43,52),
       mapGrid=rgb(54,82,100), edge=rgb(82,102,116), muted=rgb(156,174,187), white=rgb(237,244,250),
       green=rgb(85,228,139), blue=rgb(87,188,255), darkGreen=rgb(21,60,44),
       amber=rgb(255,198,83), darkAmber=rgb(76,53,21), darkBlue=rgb(23,55,87),
       cyan=rgb(100,214,245), red=rgb(247,77,80), gray=rgb(51,65,81)}
end
-- Rotorflight already applies magnetic declination.
local options={}
local function create(zone,opts)
  return {zone=zone,model={},ids={},lastSample=nil}
end
local function update(w,opts) end
local function read(w,name)
  local id=w.ids[name]
  if not id then
    local f=getFieldInfo(name)
    if not f then return nil,false end
    id=f.id
    w.ids[name]=id
  end
  local v,current,fresh=getSourceValue(id)
  if not current then return nil,false end
  return v,fresh
end
local function num(w,name)
  local v,fresh=read(w,name)
  if type(v)~="number" or v~=v or abs(v)==math.huge then return nil,false end
  return v,fresh
end
local function monitorAudio(w,mode,inside,now)
  -- A missing/invalid source breaks the audio baseline; never synthesize a
  -- transition from a lost or newly discovered source.
  local prev=w.audioMode
  if mode==nil then
    w.audioMode,w.audioInside,w.pendingVoice=nil,nil,nil
    return
  end
  if prev~=nil and mode~=prev then w.pendingVoice=mode end
  if w.pendingVoice~=nil and playFile and
      (not w.lastVoice or now<w.lastVoice or now-w.lastVoice>=60) then
    playFile(DIR..SOUNDS[w.pendingVoice]..".wav")
    w.lastVoice=now
    w.pendingVoice=nil
  end
  -- Tones only between active, post-align samples; independent of the state
  -- announcement so BRAKE/HOLD/SLEW changes cannot swallow a band transition.
  if prev and prev>=2 and mode>=2 and w.audioInside~=inside and playTone and
      (not w.lastTone or now<w.lastTone or now-w.lastTone>=15) then
    playTone(inside and 700 or 1800,60,0)
    w.lastTone=now
  end
  w.audioMode,w.audioInside=mode,inside
end
-- MSPv2 over CRSF, RF2-compatible 7-byte chunking. Foreground-only, bounded.
local GETBOX, ACKBOX, GETHOME=0x4F0C,0x4F0D,0x4F0E
local MAX_SYNC_ATTEMPTS=3
local function u16(a,i) return a[i]+256*a[i+1] end
local function s16(a,i) local x=u16(a,i);return x>=32768 and x-65536 or x end
local function s32(a,i) local x=u16(a,i)+65536*u16(a,i+2);return x>=2147483648 and x-4294967296 or x end
local function bit(v,n) return floor(v/2^n)%2==1 end
local function beginMsp(w,cmd,payload)
  local b={0,cmd%256,floor(cmd/256),#payload,0}
  for _,v in ipairs(payload) do b[#b+1]=v end
  w.msp={cmd=cmd,b=b,pos=1,seq=0,start=getTime()}
end
local function serviceMsp(w,d)
  local p=w.msp
  if not p then return end
  -- ACK is a one-way confirmation. The FC-owned dirty bit is the ACK-of-ACK;
  -- do not wait for or consume an MSP reply to the ACK command.
  if p.cmd==ACKBOX and p.pos>#p.b then
    w.msp=nil;w.ackSentAt=getTime();return
  end
  local transferAllowed=d.armed==false or (d.boxStatus~=nil and bit(d.boxStatus,5))
  if d.boxStatus==nil or d.armed==nil or
      (d.armed and (not bit(d.boxStatus,2) or not transferAllowed or (p.cmd~=GETBOX and p.cmd~=GETHOME and p.cmd~=ACKBOX))) or
      getTime()-p.start>160 then
    w.msp=nil
    if transferAllowed then
      if p.cmd==GETBOX then w.configAttempt=nil
      elseif p.cmd==GETHOME then w.homeAttempt=nil
      elseif p.cmd==ACKBOX then w.ackAttempt=nil end
    end
    return
  end
  if p.pos<=#p.b then
    if not crossfireTelemetryPush() then return end
    local f={0xC8,0xEA,0x40+p.seq+(p.pos==1 and 16 or 0)}
    for k=p.pos,math.min(p.pos+6,#p.b) do f[#f+1]=p.b[k] end
    if crossfireTelemetryPush(0x7C,f) then p.pos=p.pos+7;p.seq=(p.seq+1)%16 end
    return
  end
  local typ,a=crossfireTelemetryPop()
  if typ~=0x7B or type(a)~="table" or #a<3 or a[1]~=0xEA or a[2]~=0xC8 then return end
  local stat=a[3]
  if bit(stat,4) then
    if #a<8 or floor(stat/32)%4~=2 or u16(a,5)~=p.cmd then return end
    if bit(stat,7) then
      w.msp=nil
      if transferAllowed then
        if p.cmd==GETBOX then w.configAttempt=nil
        elseif p.cmd==GETHOME then w.homeAttempt=nil
        elseif p.cmd==ACKBOX then w.ackAttempt=nil end
      end
      return
    end
    p.rx={};p.size=u16(a,7);p.remote=stat%16
    if p.size>12 then
      w.msp=nil
      if transferAllowed then
        if p.cmd==GETBOX then w.configAttempt=nil
        elseif p.cmd==GETHOME then w.homeAttempt=nil
        elseif p.cmd==ACKBOX then w.ackAttempt=nil end
      end
      return
    end
    for k=9,math.min(#a,8+p.size) do p.rx[#p.rx+1]=a[k] end
  elseif p.rx and stat%16==(p.remote+1)%16 then
    p.remote=stat%16
    for k=4,math.min(#a,3+p.size-#p.rx) do p.rx[#p.rx+1]=a[k] end
  else return end
  if not p.rx or #p.rx<p.size then return end
  w.msp=nil
  local a=p.rx
  if p.cmd==GETBOX and #a==12 then
    local b={left=u16(a,1),right=u16(a,3),forward=u16(a,5),rear=u16(a,7),floor=s16(a,9),ceiling=s16(a,11)}
    if b.left<=500 and b.right<=500 and b.forward<=500 and b.rear<=500 and b.left+b.right>0 and b.forward+b.rear>0 and b.floor>=-100 and b.ceiling>0 and b.ceiling<=500 and b.floor<b.ceiling then
      w.boxDims=b;w.lastSyncAttempt=nil
    else w.configAttempt=nil end
  elseif p.cmd==GETHOME and #a==10 then
    local lat,lon,heading=s32(a,1)/1e7,s32(a,5)/1e7,u16(a,9)/100
    if abs(lat)<=90 and abs(lon)<=180 and heading<360 then
      w.boxHome={lat=lat,lon=lon,heading=heading,coslat=cos(lat*rad)}
      w.home=w.boxHome;w.lastSyncAttempt=nil
    end
  end
end
local function syncBox(w,d)
  if not crossfireTelemetryPush or not crossfireTelemetryPop then return end
  local t=getTime()
  if not w.lastForeground or t-w.lastForeground>100 or t<w.lastForeground then
    w.configAttempt=nil;w.homeAttempt=nil;w.ackAttempt=nil;w.msp=nil
  end
  w.lastForeground=t
  if d.boxStatus==nil or d.armed==nil then w.msp=nil;w.configAttempt=nil;w.homeAttempt=nil;return end
  local dirty=bit(d.boxStatus,2)
  if w.lastDirty~=nil and dirty~=w.lastDirty then w.configAttempt=nil;w.homeAttempt=nil;w.ackAttempt=nil;w.ackSentAt=nil;w.configRetries=0;w.homeRetries=0;w.ackRetries=0;w.lastSyncAttempt=nil;if dirty then w.boxDims=nil;w.boxHome=nil;w.home=nil end end
  w.lastDirty=dirty
  if w.msp then serviceMsp(w,d);return end
  -- A dirty bit is an FC event: fetch the complete snapshot, including home,
  -- then ACK the exact dimensions. Do not poll; retries are timeout-driven.
  local transferAllowed=d.armed==false or bit(d.boxStatus,5)
  local retryDue=not w.lastSyncAttempt or t<w.lastSyncAttempt or t-w.lastSyncAttempt>=250
  if dirty and w.ackAttempt and w.ackSentAt and retryDue and transferAllowed then
    w.ackAttempt=nil;w.ackSentAt=nil
  end
  if dirty and transferAllowed and not w.boxDims and retryDue and not w.configAttempt and (w.configRetries or 0)<MAX_SYNC_ATTEMPTS then
    w.configRetries=(w.configRetries or 0)+1;w.configAttempt=true;w.lastSyncAttempt=t;beginMsp(w,GETBOX,{})
  elseif dirty and transferAllowed and w.boxDims and bit(d.boxStatus,4) and not w.boxHome and retryDue and not w.homeAttempt and (w.homeRetries or 0)<MAX_SYNC_ATTEMPTS then
    w.homeRetries=(w.homeRetries or 0)+1;w.homeAttempt=true;w.lastSyncAttempt=t;beginMsp(w,GETHOME,{})
  elseif dirty and transferAllowed and w.boxDims and (w.boxHome or not bit(d.boxStatus,4)) and retryDue and not w.ackAttempt and (w.ackRetries or 0)<MAX_SYNC_ATTEMPTS then
    w.ackRetries=(w.ackRetries or 0)+1;local a=w.boxDims
    local payload={a.left%256,floor(a.left/256),a.right%256,floor(a.right/256),
      a.forward%256,floor(a.forward/256),a.rear%256,floor(a.rear/256),
      a.floor%256,floor((a.floor%65536)/256),a.ceiling%256,floor(a.ceiling/256)}
    w.ackAttempt=true;w.lastSyncAttempt=t;w.ackSentAt=nil;beginMsp(w,ACKBOX,payload)
  end
end
local boxSounds={[1]="boxarmed",[2]="boxactive",[3]="boxviolated",[4]="boxunavailable"}
local function monitorBoxAudio(w,d)
  local state=d.boxStatus and (bit(d.boxStatus,3) and 4 or d.boxStatus%4)
  if state==nil then w.boxAudio=nil;return end
  if w.boxAudio~=nil and state~=w.boxAudio and boxSounds[state] and playFile then
    playFile(DIR..boxSounds[state]..".wav")
  end
  w.boxAudio=state
end

local function sample(w)
  local now=getTime()
  if w.lastSample and now>=w.lastSample and now-w.lastSample<10 then return w.model end
  w.lastSample=now
  local d=w.model
  d.tx=num(w,"tx-voltage")
  d.lq=num(w,"RQly")
  d.sats=num(w,"Sats")
  d.alt=num(w,"Alt")
  local gpst=num(w,"GPST")
  local packed=gpst and gpst==floor(gpst) and gpst>=16384 and gpst<=17407 and gpst%8<=4
  d.boxStatus=packed and floor(gpst/16)%64 or nil
  d.boxAltitude=d.alt
  d.speed=num(w,"GSpd")
  d.battery=num(w,"B%")
  if d.battery then d.battery=clamp(d.battery,0,100) end
  d.cell=num(w,"Cell")
  local heading,hfresh=num(w,"Hdg")
  d.heading=heading and heading%360 or nil
  if not d.heading then w.headingSeenFresh=nil
  elseif hfresh then w.headingSeenFresh=true end
  local gps,gfresh=read(w,"GPS")
  d.lat,d.lon=nil,nil
  if type(gps)=="table" and type(gps.lat)=="number" and type(gps.lon)=="number"
    and abs(gps.lat)<=90 and abs(gps.lon)<=180 and (gps.lat~=0 or gps.lon~=0)
    and d.sats and d.sats>=4 then
    d.lat,d.lon=gps.lat,gps.lon
  end
  if not d.lat then w.gpsSeenFresh=nil
  elseif gfresh then w.gpsSeenFresh=true end
  local arm,afresh=num(w,"ARM")
  -- ARM flags: bit 0 ARMED, bit 1 WAS_EVER_ARMED (set on first disarm),
  -- bit 2 WAS_ARMED_WITH_PREARM. Ignore bit 2 for session detection.
  d.armed=nil
  local ever
  if arm and arm>=0 and arm<=255 and arm==floor(arm) then
    d.armed=arm%2==1
    ever=floor(arm/2)%2==1
  end
  -- Only fresh, explicit disarmed + never-armed telemetry clears a home.
  -- Do not clear on loss of telemetry or during the first armed flight.
  if afresh and d.armed==false and ever==false and w.home then
    w.home=nil;w.boxHome=nil;w.boxDims=nil;w.configAttempt=nil;w.homeAttempt=nil
    -- Do not reuse pre-restart freshness records for a new capture.
    w.gpsSeenFresh,w.headingSeenFresh=nil,nil
  end
  -- A valid sensor must have been observed fresh since startup/reset/loss,
  -- and still be current. Do not require GPS and Hdg to arrive together:
  -- unchanged headings can be transmitted much less frequently than GPS.
  d.gpsReady=d.lat~=nil and w.gpsSeenFresh==true
  d.headingReady=d.heading~=nil and w.headingSeenFresh==true
  -- The observed change of a current ARM value is itself evidence of a
  -- new arming packet, even if its shorter freshness flag has expired.
  -- Only capture on an observed disarmed -> armed edge; never late in flight.
  if d.boxStatus~=nil then
    w.boxPresent=true
    if not bit(d.boxStatus,4) then w.boxHome=nil;w.homeAttempt=nil end
    w.home=w.boxHome
  end
  if not w.boxPresent and d.boxStatus==nil and not w.home and d.armed and w.lastArm==false and d.gpsReady and d.headingReady then
    w.home={lat=d.lat,lon=d.lon,heading=d.heading,coslat=cos(d.lat*rad)}
  end
  -- Never infer an arming edge across an unknown interval.
  w.lastArm=d.armed
  d.mode,d.inside=nil,nil
  if packed then
    d.mode=gpst%8
    if d.mode>0 then d.inside=bit(gpst,3) end
  elseif gpst and gpst==floor(gpst) and abs(gpst)<=4 then
    d.mode=abs(gpst)
    if d.mode>0 then d.inside=gpst>0 end
  end
  -- Don't let an old active GPST sample contradict a confirmed disarm.
  if d.armed==false and d.mode~=nil then d.mode,d.inside=0,nil end
  monitorBoxAudio(w,d)
  if d.boxStatus and d.boxStatus%4==3 then w.audioMode,w.audioInside,w.pendingVoice=nil,nil,nil else monitorAudio(w,d.mode,d.inside,now) end
  d.boxDims=w.boxDims
  d.boxSynced=d.boxStatus~=nil and not bit(d.boxStatus,2) and w.boxDims~=nil and w.boxHome~=nil
  local home=w.home
  d.takeoff=home and home.heading or nil
  d.right,d.forward,d.dist,d.bearing=nil,nil,nil,nil
  if home and d.lat then
    local lat=home.lat*rad
    local ww=sqrt(1-0.00669437999*sin(lat)^2)
    local mn=111319.49*(1-0.00669437999)/ww^3
    local me=111319.49*home.coslat/ww
    local north=(d.lat-home.lat)*(d.boxStatus~=nil and mn or 111319.49)
    local east=((d.lon-home.lon+180)%360-180)*(d.boxStatus~=nil and me or 111319.49*home.coslat)
    local a=home.heading*rad
    d.right=east*cos(a)-north*sin(a)
    d.forward=north*cos(a)+east*sin(a)
    d.dist=sqrt(north*north+east*east)
    if d.dist>2 then d.bearing=(atan2(-east,-north)/rad)%360 end
  end
  return d
end
local function background(w) sample(w) end
local function fmt(v,f) return v~=nil and string.format(f,v) or "--" end
local function deg(v) return v~=nil and string.format("%03d°",round(v)%360) or "--" end
local function config(w,event)
  -- Fullscreen callback has a key/event argument, even when it is zero.
  -- Ordinary widget drawing coordinates are relative to its own zone.
  local full=event~=nil
  local ww=full and LCD_W or w.zone.w
  local hh=full and LCD_H or w.zone.h
  if not ww or not hh then ww,hh=800,480 end
  w.width,w.height=ww,hh
  w.s=math.min(ww/800,hh/480)
  w.ox=round((ww-800*w.s)/2)
  w.oy=round((hh-480*w.s)/2)
end
local function X(w,x) return round(w.ox+x*w.s) end
local function Y(w,y) return round(w.oy+y*w.s) end
local function S(w,x) return math.max(1,round(x*w.s)) end
local function rect(w,x,y,ww,hh,c)
  lcd.drawFilledRectangle(X(w,x),Y(w,y),S(w,ww),S(w,hh),c)
end
local function outline(w,x,y,ww,hh,c)
  lcd.drawRectangle(X(w,x),Y(w,y),S(w,ww),S(w,hh),c)
end
local function line(w,x1,y1,x2,y2,c,pattern)
  local s,ox,oy=w.s,w.ox,w.oy
  lcd.drawLine(floor(ox+x1*s+.5),floor(oy+y1*s+.5),
    floor(ox+x2*s+.5),floor(oy+y2*s+.5),pattern or SOLID,c)
end
local function circle(w,x,y,r,c)
  lcd.drawCircle(X(w,x),Y(w,y),S(w,r),c)
end
local function dot(w,x,y,r,c)
  lcd.drawFilledCircle(X(w,x),Y(w,y),S(w,r),c)
end
local function tri(w,x1,y1,x2,y2,x3,y3,c)
  local s,ox,oy=w.s,w.ox,w.oy
  lcd.drawFilledTriangle(floor(ox+x1*s+.5),floor(oy+y1*s+.5),
    floor(ox+x2*s+.5),floor(oy+y2*s+.5),floor(ox+x3*s+.5),floor(oy+y3*s+.5),c)
end
local TINY=TINSIZE or SMLSIZE or 0
local SMALL=SMLSIZE or 0
local MEDIUM=MIDSIZE or 0
local LARGE=DBLSIZE or MEDIUM
local CENTER_FLAG=CENTER or 0
local RIGHT_FLAG=RIGHT or 0
local function text(w,x,y,str,c,maxw,maxh,align)
  -- Fixed fonts only: no gsub, font fitting, text measurement or cache.
  -- Smaller physical layouts get one smaller style for the numeric values.
  local f
  if maxh<=20 then f=TINY
  elseif maxh<=29 then f=SMALL
  elseif maxh<=36 then f=w.s<0.8 and SMALL or MEDIUM
  else f=w.s<0.8 and MEDIUM or LARGE end
  local flags=f+c
  if align=="center" then flags=flags+CENTER_FLAG
  elseif align=="right" then flags=flags+RIGHT_FLAG end
  lcd.drawText(X(w,x),Y(w,y),str,flags)
end
local function rotate(x,y,s,c) return x*c-y*s,x*s+y*c end
-- Only tail lines can exceed the half-square hub margin. Clip those
-- segments at the map boundary, keeping the GPS/rotor position exact.
local function clipLine(w,x1,y1,x2,y2,c,l,t,r,b)
  local dx,dy=x2-x1,y2-y1
  local lo,hi=0,1
  if dx==0 then if x1<l or x1>r then return end
  else
    local u,v=(l-x1)/dx,(r-x1)/dx
    lo=math.max(lo,math.min(u,v));hi=math.min(hi,math.max(u,v))
  end
  if dy==0 then if y1<t or y1>b then return end
  else
    local u,v=(t-y1)/dy,(b-y1)/dy
    lo=math.max(lo,math.min(u,v));hi=math.min(hi,math.max(u,v))
  end
  if lo<=hi then line(w,x1+lo*dx,y1+lo*dy,x1+hi*dx,y1+hi*dy,c) end
end
local function heli(w,x,y,ang,size,l,t,r,b)
  local s,c=sin(ang*rad),cos(ang*rad)
  local function pt(a,b) local xx,yy=rotate(a*size,b*size,s,c);return x+xx,y+yy end
  local function seg(a,bp,d,e,cc)
    local x1,y1=pt(a,bp);local x2,y2=pt(d,e)
    if l and (x1<l or x1>r or y1<t or y1>b or x2<l or x2>r or y2<t or y2>b) then
      clipLine(w,x1,y1,x2,y2,cc,l,t,r,b)
    else line(w,x1,y1,x2,y2,cc) end
  end
  -- Rotor disc centered on GPS position. It stays circular during yaw.
  circle(w,x,y,21*size,col.blue)
  local ax,ay=pt(0,-17);local bx,by=pt(-6,8);local cx,cy=pt(6,8)
  tri(w,ax,ay,bx,by,cx,cy,col.blue)
  seg(0,8,0,28,col.blue)       -- tail boom
  seg(0,24,5,24,col.blue)      -- side-mounted tail rotor shaft
  seg(5,16,5,32,col.white)     -- tail rotor edge-on in the top view
end
local function compass(w,d)
  local x,y=104,257
  text(w,x,102,"HEADING",col.muted,180,19,"center")
  text(w,x,119,deg(d.heading),col.white,180,35,"center")
  circle(w,x,y,85,col.edge);circle(w,x,y,65,col.grid)
  local h=d.heading or 0
  local ss,cc=sin(-h*rad),cos(-h*rad)
  for i=1,#ticks do
    local k=ticks[i];local dx,dy=rotate(k[1],k[2],ss,cc)
    local n=k[3] and 71 or 79
    line(w,x+dx*83,y+dy*83,x+dx*n,y+dy*n,col.muted)
  end
  local names={"N","E","S","W"}
  for i=1,4 do
    local a=((i-1)*90-h)*rad
    text(w,x+67*sin(a),y-67*cos(a)-7,names[i],col.white,22,16,"center")
  end
  if d.bearing and d.heading then
    local a=(d.bearing-d.heading)*rad
    local s,c=sin(a),cos(a)
    local function p(x1,y1) local dx,dy=rotate(x1,y1,s,c);return x+dx,y+dy end
    local ax,ay=p(0,-72);local bx,by=p(-10,-49);local cx,cy=p(10,-49)
    local ex,ey=p(0,-50)
    tri(w,ax,ay,bx,by,cx,cy,col.green)
    local sx,sy=p(0,-31)
    line(w,sx,sy,ex,ey,col.green)
  end
  tri(w,x,163,x-6,172,x+6,172,col.blue)
  heli(w,x,y,0,1.44)
  text(w,x,345,"DISTANCE HOME",col.muted,185,19,"center")
  text(w,x,364,fmt(d.dist,"%.1f m"),col.green,185,34,"center")
end
local function boxColor(d)
  if not d.boxSynced or bit(d.boxStatus,3) then return col.muted end
  local state=d.boxStatus%4
  return state==1 and col.amber or state==2 and col.green or state==3 and col.red or col.muted
end
local function map(w,d)
  local l,top,ww,hh=210,149.25,396,247.5
  local hx,hy=l+ww/2,top+hh*.8
  -- Eight square columns, five square rows. Zoom out as the GPS/rotor
  -- hub reaches half a division from any edge, with 20% zoom-in hysteresis.
  local step=w.mapStep or 5
  if not d.takeoff then step=5
  elseif d.right or d.boxSynced then
    local needed=0
    if d.right then needed=math.max(abs(d.right)/3.5,d.forward/3.5,-d.forward/.5) end
    if d.boxSynced then
      local b=d.boxDims
      needed=math.max(needed,b.left/3.5,b.right/3.5,b.forward/3.5,b.rear/.75)
    end
    while needed>=step do step=step*2 end
    while step>5 and needed<.8*(step/2) do step=step/2 end
  end
  w.mapStep=step
  local extent=8*step
  local scale=ww/extent
  rect(w,l,top,ww,hh,col.panel)
  outline(w,l,top,ww,hh,col.edge)
  for i=1,7 do local xx=l+i*ww/8;line(w,xx,top+1,xx,top+hh-2,col.mapGrid) end
  for i=1,4 do local yy=top+i*hh/5;line(w,l+1,yy,l+ww-2,yy,col.mapGrid) end
  if d.boxSynced and d.boxDims then
    local b=d.boxDims
    local x1,x2=hx-b.left*scale,hx+b.right*scale
    local y1,y2=hy-b.forward*scale,hy+b.rear*scale
    local c=boxColor(d)
    local ax,bx=math.max(x1,l+1),math.min(x2,l+ww-1)
    local ay,by=math.max(y1,top+1),math.min(y2,top+hh-1)
    if ax<=bx and ay<=by then
      if x1>=l+1 and x1<=l+ww-1 then line(w,x1,ay,x1,by,c) end
      if x2>=l+1 and x2<=l+ww-1 then line(w,x2,ay,x2,by,c) end
      if y1>=top+1 and y1<=top+hh-1 then line(w,ax,y1,bx,y1,c) end
      if y2>=top+1 and y2<=top+hh-1 then line(w,ax,y2,bx,y2,c) end
    end
  end
  text(w,hx,top+3,"FORWARD",col.muted,145,15,"center")
  if d.takeoff then
  circle(w,hx,hy,10,col.green)
  tri(w,hx,hy-10,hx-8,hy-2,hx+8,hy-2,col.green)
  rect(w,hx-5,hy-2,11,9,col.green);rect(w,hx-1,hy+2,3,5,col.panel)
  text(w,hx,hy+12,"HOME",col.green,80,20,"center")
  if d.right then
    local xx=hx+d.right*scale
    local yy=hy-d.forward*scale
    line(w,hx,hy,xx,yy,col.green,DOTTED or SOLID)
    if d.heading then heli(w,xx,yy,d.heading-d.takeoff,1,l+1,top+1,l+ww-1,top+hh-1)
    else circle(w,xx,yy,6,col.blue) end
  else
    text(w,hx,top+100,"GPS LOST",col.amber,260,35,"center")
  end
  -- North is fixed relative to takeoff heading (not current yaw).
  local na=-d.takeoff*rad
  local nx,ny=l+ww-40,top+35
  local fx,fy=sin(na),-cos(na)
  local rx,ry=cos(na),sin(na)
  local tx,ty=nx+15*fx,ny+15*fy
  local bx,by=nx+8*fx,ny+8*fy
  line(w,nx-5*fx,ny-5*fy,bx,by,col.white)
  tri(w,tx,ty,bx+4*rx,by+4*ry,bx-4*rx,by-4*ry,col.white)
  text(w,nx+27*fx,ny+27*fy-8,"N",col.white,25,15,"center")
  else
    local msg
    if not d.gpsReady then msg="WAITING FOR GPS"
    elseif not d.headingReady then msg="WAITING FOR HEADING"
    elseif d.armed==true then msg="HOME NOT SET"
    elseif d.armed==false then msg="WAITING TO ARM"
    else msg="WAITING FOR ARM" end
    text(w,hx,top+100,msg,col.amber,370,35,"center")
  end
  local sx,sy=l+14,top+hh-14
  line(w,sx,sy,sx+step*scale,sy,col.muted)
  line(w,sx,sy-3,sx,sy+3,col.muted)
  line(w,sx+step*scale,sy-3,sx+step*scale,sy+3,col.muted)
  text(w,sx,sy-17,tostring(step).." m",col.muted,70,15)
  text(w,l,409,string.format("%d x %d m",extent,5*step),col.muted,180,18)
  text(w,l+ww,409,"TAKEOFF REF "..deg(d.takeoff),col.muted,180,18,"right")
end
local function metrics(w,d)
  line(w,619,122,619,405,col.grid)
  text(w,634,126,"ALTITUDE",col.muted,150,19)
  text(w,634,148,fmt(d.alt,"%.1f m"),col.white,150,35)
  if d.boxDims and d.boxStatus~=nil and not bit(d.boxStatus,2) then
    local b=d.boxDims
    rect(w,634,183,140,8,col.grid);rect(w,775,184,5,6,col.edge)
    if d.boxAltitude and d.boxAltitude>0 then rect(w,637,185,math.max(1,134*clamp(d.boxAltitude/b.ceiling,0,1)),4,boxColor(d)) end
    local floorX=637+134*clamp(b.floor/b.ceiling,0,1)
    line(w,floorX,182,floorX,191,col.white)
  end
  line(w,634,193,781,193,col.grid)
  text(w,634,200,"GROUND SPEED",col.muted,150,19)
  text(w,634,222,fmt(d.speed,"%.1f m/s"),col.white,150,35)
  line(w,634,266,781,266,col.grid)
  text(w,634,274,"FUEL",col.muted,150,19)
  local bc=d.battery and (d.battery<25 and col.amber or col.green) or col.muted
  text(w,634,289,d.battery and string.format("%d%%",round(d.battery)) or "--",bc,150,35)
  rect(w,634,331,140,12,col.grid);rect(w,775,334,5,6,col.edge)
  if d.battery and d.battery>0 then rect(w,637,334,math.max(1,134*d.battery/100),6,bc) end
  text(w,634,363,"AVG. CELL",col.muted,150,18)
  text(w,634,380,fmt(d.cell,"%.2f V"),col.white,150,34)
end
local function dashboard(w,d)
  text(w,18,7,"ROTORFLIGHT GPS",col.white,290,29)
  text(w,320,9,"TX "..fmt(d.tx,"%.1f V"),col.white,130,26)
  text(w,468,9,"LQ "..fmt(d.lq,"%d%%"),d.lq and col.green or col.muted,126,26)
  text(w,780,9,"GPS "..fmt(d.sats,"%d SAT"),d.sats and d.sats>=4 and col.green or col.muted,165,26,"right")
  local status,fill,ink="ARM UNKNOWN",col.darkAmber,col.amber
  if d.mode~=nil then
    status=STATES[d.mode]
    if d.mode==0 then
      if d.armed==false then status="DISARMED" end
      fill,ink=col.gray,col.white
    elseif d.mode==2 then fill,ink=col.darkAmber,col.amber
    elseif d.mode==1 or d.mode==4 then fill,ink=col.darkBlue,col.cyan
    else fill,ink=col.darkGreen,col.green end
  elseif d.armed==true then status,fill,ink="ARMED",col.gray,col.white
  elseif d.armed==false then status,fill,ink="DISARMED",col.gray,col.white end
  if d.armed==nil and d.mode==nil and d.lq==nil and d.lat==nil and d.heading==nil and d.alt==nil then
    status="NO TELEMETRY"
  end
  -- Box monitoring does not run the hold controller until violation.
  -- Regular hold still takes precedence (FC publishes Box OFF).
  if d.armed==true and d.boxStatus~=nil then
    local boxState=d.boxStatus%4
    if bit(d.boxStatus,3) then status,fill,ink="BOX UNAVAILABLE",col.darkAmber,col.amber
    elseif boxState==3 then status,fill,ink="BOX VIOLATED",col.red,col.white
    elseif boxState==2 then status,fill,ink="BOX ACTIVE",col.darkGreen,col.green
    elseif boxState==1 then status,fill,ink="BOX ARMED",col.darkAmber,col.amber
    elseif bit(d.boxStatus,2) and (d.mode==nil or d.mode==0) then status,fill,ink="BOX SYNC REQUIRED",col.darkAmber,col.amber end
  end
  rect(w,14,46,772,54,fill)
  text(w,400,45,status,ink,740,47,"center")
  compass(w,d);map(w,d);metrics(w,d)
  line(w,14,450,786,450,col.grid)
  text(w,18,459,d.lat and string.format("LAT %.6f   LON %.6f",d.lat,d.lon) or "LAT --   LON --",col.muted,455,20)
  text(w,400,459,"LIVE TELEMETRY",col.green,245,20,"center")
  text(w,784,459,"v0.6 LIVE",col.muted,135,20,"right")
end
local function refresh(w,event,touch)
  palette()
  local d=sample(w)
  config(w,event)
  -- A small widget is only a launcher; use the widget full-screen menu.
  if w.width<250 or w.height<130 then
    lcd.drawFilledRectangle(0,0,w.width,w.height,col.bg)
    lcd.drawText(3,2,"GPSLive",col.green)
    if w.height>35 then lcd.drawText(3,22,"Full screen",col.white) end
    return
  end
  -- Clear entire current buffer to avoid letterbox remnants on other radios.
  lcd.drawFilledRectangle(0,0,w.width,w.height,col.bg)
  syncBox(w,d)
  dashboard(w,d)
end
return {name=NAME,options=options,create=create,update=update,background=background,refresh=refresh}
