-- GPSLive v0.16 | persistent map / selectable RF2 diagnostics for EdgeTX 2.12.6
-- GPSLive: event-driven MSP config and captured home; no periodic polling.
local NAME = "GPSLive"
local loadMailbox=loadScript and loadScript("/SCRIPTS/RF2/gpsMailbox.lua")
local MB=loadMailbox and loadMailbox()
local DIR = "/WIDGETS/GPSLive/voice/"
local STATES = {[0]="OFF","ALIGN","BRAKE","POSITION HOLD","SLEW","WAYPOINT","WAYPOINT ARMED"}
local SOUNDS = {[0]="off","align","brake","hold","slew","waypoint","waypointarmed"}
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
-- EdgeTX Widget Settings: Debug OFF = normal map; ON = diagnostics.
-- EdgeTX BOOL widget options are numeric: 0 = map, 1 = diagnostics.
local options={{"Debug",BOOL,0}}
local function debugEnabled(opts)
  local v=opts and opts.Debug
  if v==nil and opts then v=opts[1] end
  return v==1 or v==true
end
local function create(zone,opts)
  opts=opts or {}
  return {zone=zone,options=opts,debugMode=debugEnabled(opts),model={},ids={},lastSample=nil,dbg={},bus=MB and MB.new(9)}
end
local function update(w,opts)
  w.options=opts or {}
  w.debugMode=debugEnabled(w.options)
end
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
local function monitorAudio(w,mode,inside,now,armed,arming)
  -- A missing/invalid source breaks the audio baseline; never synthesize a
  -- transition from a lost or newly discovered source.
  local prev=w.audioMode
  if mode==nil then
    w.audioMode,w.audioInside,w.pendingVoice=nil,nil,nil
    return
  end
  if prev~=nil and mode~=prev then
    if mode==0 and (armed~=true or arming) then w.pendingVoice=nil
    else w.pendingVoice=mode end
  end
  -- Manual is a return-to-pilot alert, not an arming/disarming announcement.
  if w.pendingVoice==0 and (armed~=true or arming) then w.pendingVoice=nil end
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
-- RF2 owns CRSF; GPSLive owns slots 9..16 and caches validated messages.
local function bit(v,n) return floor(v/2^n)%2==1 end
local function readBridgeDiagnostics(w)
  local g=w.dbg
  g.bridgePresent=w.bus~=nil and w.bus.peer~=0
  g.bridgeEpoch=w.bus and w.bus.peer or nil
  g.bridgeMask=g.bridgeMask or 0
  g.bridgeCode=g.bridgeCode or 0
  local packed=g.packedCounts or 0
  if packed<0 then packed=packed+4294967296 end
  local function nibble(n) return floor(packed/2^(4*n))%16 end
  g.boxReq=nibble(0);g.homeReq=nibble(1);g.ackReq=nibble(2)
  g.txFrames=nibble(3);g.rxFrames=nibble(4);g.responses=nibble(5)
  g.timeouts=nibble(6);g.errors=nibble(7)
  local t=getTime()
  g.bridgeFresh=g.bridgeHeartbeat~=nil and g.bridgeHeartbeat>0 and
    t>=g.bridgeHeartbeat-1 and t-(g.bridgeHeartbeat-1)<=150
  local names={[0]="IDLE",[1]="MSP PENDING",[2]="GATE CLOSED",[3]="MSP ERROR",[4]="TIMEOUT"}
  g.bridgeState=names[g.bridgeCode] or ("CODE "..tostring(g.bridgeCode))
end
local function readBridge(w,d)
  local g=w.dbg
  if w.bus then
    w.bus:poll(function(kind,p)
      if kind==MB.STATUS then
        g.bridgeMask,g.bridgeCode,g.packedCounts,g.bridgeHeartbeat=p[1],p[2],p[3],p[4]
      elseif kind==MB.DIMS then
        local l,r,f,b,lo,hi=p[1],p[2],p[3],p[4],p[5],p[6]
        g.bridgeHeartbeat=p[7]
        if l>=0 and l<=500 and r>=0 and r<=500 and f>=0 and f<=500 and b>=0 and b<=500 and
          l+r>0 and f+b>0 and lo>=-100 and hi>0 and hi<=500 and lo<hi then
          w.boxDims={left=l,right=r,forward=f,rear=b,floor=lo,ceiling=hi}
        end
      elseif kind==MB.HOME then
        local lat,lon,hd=p[1],p[2],p[3]
        g.bridgeHeartbeat=p[4]
        if p[5]==1 and abs(lat)<=900000000 and abs(lon)<=1800000000 and hd>=0 and hd<36000 then
          w.boxHome={lat=lat/1e7,lon=lon/1e7,heading=hd/100,coslat=cos(lat/1e7*rad)}
          g.homeLat,g.homeLon,g.homeHeading=lat/1e7,lon/1e7,hd/100
        end
      elseif kind==MB.WAYPOINT then
        g.bridgeHeartbeat=p[6]
        if p[1]>0 and abs(p[2])<=900000000 and abs(p[3])<=1800000000 and p[5]>0 then
          w.waypoint={id=p[1],lat=p[2],lon=p[3],alt=p[4],token=p[5]}
        else w.waypoint=nil end
        w.consumedToken=nil;w.renderedToken=nil
      end
    end,function()
      w.boxDims=nil;w.boxHome=nil;w.home=nil;w.waypoint=nil
      w.consumedToken=nil;w.renderedToken=nil
      g.bridgeHeartbeat=nil;g.bridgeMask=0;g.bridgeCode=0;g.packedCounts=0
      g.homeLat,g.homeLon,g.homeHeading=nil,nil,nil
      w.lastHeartbeat=nil
    end)
  end
  readBridgeDiagnostics(w)
  if not g.bridgePresent then g.stage="WAIT RF2 BRIDGE";w.home=w.boxHome or w.home;return end
  if not g.bridgeFresh then g.stage="WAIT RF2 TELEMETRY";w.home=w.boxHome or w.home;return end
  w.home=w.boxHome or w.home
  local dirty= d.boxStatus~=nil and bit(d.boxStatus,2)
  if not dirty and w.boxDims and w.boxHome then w.dbg.stage="SYNC COMPLETE"
  elseif dirty and not w.boxDims then
    w.dbg.stage=(w.dbg.bridgeCode==4 and "GET BOX TIMEOUT" or "WAIT BOX DIMS")
  elseif dirty and bit(d.boxStatus,4) and not w.boxHome then
    w.dbg.stage=(w.dbg.bridgeCode==4 and "GET HOME TIMEOUT" or "WAIT HOME")
  elseif dirty then w.dbg.stage="WAIT ACK / DIRTY CLEAR"
  else w.dbg.stage=w.dbg.bridgeState end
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
  local gpst,gpstFresh=num(w,"GPST")
  d.rawGPST,d.gpstFresh=gpst,gpstFresh
  local packed=gpst and gpst==floor(gpst) and gpst>=16384 and gpst<=18431 and gpst%8<=6
  d.boxStatus=packed and floor(gpst/16)%64 or nil
  d.waypointDirty=packed and bit(gpst,10) or false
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
  d.rawARM,d.armFresh=arm,afresh
  -- ARM flags: bit 0 ARMED, bit 1 WAS_EVER_ARMED (set on first disarm),
  -- bit 2 WAS_ARMED_WITH_PREARM. Ignore bit 2 for session detection.
  d.armed=nil
  local ever
  if arm and arm>=0 and arm<=255 and arm==floor(arm) then
    d.armed=arm%2==1
    ever=floor(arm/2)%2==1
  end
  -- Home is a takeoff reference, not an arming-state display. Keep the last
  -- verified reference and box dimensions through disarm/rearm cycles.
  -- A valid sensor must have been observed fresh since startup/reset/loss,
  -- and still be current. Do not require GPS and Hdg to arrive together:
  -- unchanged headings can be transmitted much less frequently than GPS.
  d.gpsReady=d.lat~=nil and w.gpsSeenFresh==true
  d.headingReady=d.heading~=nil and w.headingSeenFresh==true
  -- The observed change of a current ARM value is itself evidence of a
  -- new arming packet, even if its shorter freshness flag has expired.
  -- Only capture on an observed disarmed -> armed edge; never late in flight.
  readBridge(w,d)
  if d.boxStatus~=nil then w.boxPresent=true end
  if not w.boxPresent and d.boxStatus==nil and not w.home and d.armed and w.lastArm==false and d.gpsReady and d.headingReady then
    w.home={lat=d.lat,lon=d.lon,heading=d.heading,coslat=cos(d.lat*rad)}
  end
  local arming=d.armed==true and w.lastArm~=true
  -- Display-only grace period for the initial armed synchronization.
  if d.armed==true and w.lastArm==false then w.syncDisplayArmedAt=now
  elseif d.armed~=true then w.syncDisplayArmedAt=nil end
  -- Never infer an arming edge across an unknown interval.
  w.lastArm=d.armed
  d.mode,d.inside=nil,nil
  if packed then
    d.mode=gpst%8
    if d.mode>0 then d.inside=bit(gpst,3) end
  elseif gpst and gpst==floor(gpst) and abs(gpst)<=5 then
    d.mode=abs(gpst)
    if d.mode>0 then d.inside=gpst>0 end
  end
  -- Don't let an old active GPST sample contradict a confirmed disarm.
  if d.armed==false and d.mode~=nil then d.mode,d.inside=0,nil end
  -- Mode 6 + dirty advertises a captured target but is not yet acknowledged.
  -- Keep audio quiet until the FC clears dirty (or directly enters traversal).
  monitorBoxAudio(w,d)
  local audioMode=d.mode==6 and d.waypointDirty and 3 or d.mode
  if d.boxStatus and d.boxStatus%4==3 then w.audioMode,w.audioInside,w.pendingVoice=nil,nil,nil else monitorAudio(w,audioMode,d.inside,now,d.armed,arming) end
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
  d.targetRight,d.targetForward,d.targetId=nil,nil,nil
  d.waypointAck=nil
  if packed and d.gpstFresh and d.armed==true and (d.mode==5 or d.mode==6) then d.waypointAck=not d.waypointDirty end
  if d.armed==true and (d.mode==5 or d.mode==6) and w.dbg.bridgePresent and w.dbg.bridgeFresh and w.waypoint and home then
    local lat,lon,alt,id=w.waypoint.lat,w.waypoint.lon,w.waypoint.alt,w.waypoint.id
    if lat and lon and alt and id and id~=0 and abs(lat)<=900000000 and abs(lon)<=1800000000 then
      local a=home.heading*rad
      local ww=sqrt(1-0.00669437999*sin(home.lat*rad)^2)
      local n=(lat/1e7-home.lat)*111319.49*(1-0.00669437999)/ww^3
      local e=((lon/1e7-home.lon+180)%360-180)*111319.49*home.coslat/ww
      d.targetRight=e*cos(a)-n*sin(a);d.targetForward=n*cos(a)+e*sin(a)
      d.targetId=id
    end
  else d.targetId=nil end
  if d.armed==false or (d.mode~=5 and d.mode~=6) then
    w.waypoint=nil;w.renderedToken=nil;w.consumedToken=nil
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
  local x,y=696,273
  text(w,x,118,"HEADING",col.muted,180,19,"center")
  text(w,x,135,deg(d.heading),col.white,180,35,"center")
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
  tri(w,x,179,x-6,188,x+6,188,col.blue)
  heli(w,x,y,0,1.44)
  text(w,x,361,"DISTANCE HOME",col.muted,185,19,"center")
  text(w,x,380,fmt(d.dist,"%.1f m"),col.green,185,34,"center")
end
local function boxColor(d)
  if not d.boxSynced or bit(d.boxStatus,3) then return col.muted end
  local state=d.boxStatus%4
  return state==1 and col.amber or state==2 and col.green or state==3 and col.red or col.muted
end
local function map(w,d)
  local l,top,ww,hh=192,149.25,396,247.5
  local hx,hy=l+ww/2,top+hh*.8
  -- Eight square columns, five square rows. Zoom out as the GPS/rotor
  -- hub reaches half a division from any edge, with 20% zoom-in hysteresis.
  local step=w.mapStep or 5
  if not d.takeoff then step=5
  elseif d.right or d.boxSynced or d.targetRight then
    local needed=0
    if d.right then needed=math.max(abs(d.right)/3.5,d.forward/3.5,-d.forward/.5) end
    if d.targetRight then needed=math.max(needed,abs(d.targetRight)/3.5,d.targetForward/3.5,-d.targetForward/.5) end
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
    if d.targetRight then
      local tx,ty=hx+d.targetRight*scale,hy-d.targetForward*scale
      line(w,xx,yy,tx,ty,col.cyan,DOTTED or SOLID)
      line(w,tx-6,ty-6,tx+6,ty+6,col.cyan)
      line(w,tx-6,ty+6,tx+6,ty-6,col.cyan)
      -- Acknowledge mailbox consumption only after the target is visible.
      if d.mode==6 and d.waypointDirty and d.targetId and d.targetId>0 and
         w.waypoint and w.waypoint.id==d.targetId then w.renderedToken=w.waypoint.token end
    end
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
    if d.lat then
      -- Without a takeoff reference, show the live GPS position at map center.
      -- Relative motion/boundaries become available once home is captured.
      if d.heading then heli(w,hx,hy,d.heading,1,l+1,top+1,l+ww-1,top+hh-1)
      else circle(w,hx,hy,7,col.blue) end
      if d.armed==true then text(w,hx,top+100,"HOME NOT SET",col.amber,370,35,"center") end
    elseif d.armed==true then
      local msg=not d.gpsReady and "WAITING FOR GPS" or "GPS POSITION UNAVAILABLE"
      text(w,hx,top+100,msg,col.amber,370,35,"center")
    end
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
  text(w,22,121,"ALTITUDE",col.muted,150,19)
  text(w,22,143,fmt(d.alt,"%.1f m"),col.white,150,35)
  if d.boxDims and d.boxStatus~=nil and not bit(d.boxStatus,2) then
    local b=d.boxDims
    rect(w,22,185,140,8,col.grid);rect(w,163,186,5,6,col.edge)
    if d.boxAltitude and d.boxAltitude>0 then rect(w,25,187,math.max(1,134*clamp(d.boxAltitude/b.ceiling,0,1)),4,boxColor(d)) end
    local floorX=25+134*clamp(b.floor/b.ceiling,0,1)
    line(w,floorX,184,floorX,193,col.white)
  end
  line(w,22,211,169,211,col.grid)
  text(w,22,222,"GROUND SPEED",col.muted,150,19)
  text(w,22,244,fmt(d.speed,"%.1f m/s"),col.white,150,35)
  line(w,22,286,169,286,col.grid)
  text(w,22,297,"FUEL",col.muted,150,19)
  local bc=d.battery and (d.battery<25 and col.amber or col.green) or col.muted
  text(w,22,319,d.battery and string.format("%d%%",round(d.battery)) or "--",bc,150,35)
  rect(w,22,361,140,12,col.grid);rect(w,163,364,5,6,col.edge)
  if d.battery and d.battery>0 then rect(w,25,364,math.max(1,134*d.battery/100),6,bc) end
  text(w,22,392,"AVG. CELL",col.muted,150,18)
  text(w,22,411,fmt(d.cell,"%.2f V"),col.white,150,34)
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
      if d.armed==false then status="DISARMED"
      elseif d.armed==true then status="ARMED - MANUAL" end
      fill,ink=col.gray,col.white
    elseif d.mode==6 and d.waypointDirty then status,fill,ink="WAYPOINT SYNC REQUIRED",col.darkAmber,col.amber
    elseif d.mode==2 then fill,ink=col.darkAmber,col.amber
    elseif d.mode==1 or d.mode==4 or d.mode==5 then fill,ink=col.darkBlue,col.cyan
    else fill,ink=col.darkGreen,col.green end
  elseif d.armed==true then status,fill,ink="ARMED",col.gray,col.white
  elseif d.armed==false then status,fill,ink="DISARMED",col.gray,col.white end
  if d.armed==nil and d.mode==nil and d.lq==nil and d.lat==nil and d.heading==nil and d.alt==nil then
    status="NO TELEMETRY"
  elseif d.armed==false then
    if not d.gpsReady then status="DISARMED - WAITING FOR GPS"
    elseif not d.headingReady then status="DISARMED - WAITING FOR COMPASS"
    else status="DISARMED - READY TO ARM" end
  end
  -- Box monitoring does not run the hold controller until violation.
  -- Regular hold still takes precedence (FC publishes Box OFF).
  if d.armed==true and d.boxStatus~=nil then
    local boxState=d.boxStatus%4
    if bit(d.boxStatus,3) then status,fill,ink="BOX UNAVAILABLE",col.darkAmber,col.amber
    elseif boxState==3 then status,fill,ink="BOX VIOLATED",col.red,col.white
    elseif boxState==2 then status,fill,ink="BOX ACTIVE",col.darkGreen,col.green
    elseif boxState==1 then status,fill,ink="BOX ARMED",col.darkAmber,col.amber
    elseif bit(d.boxStatus,2) and (d.mode==nil or d.mode==0) then
      local g=w.dbg
      local t=getTime()
      local initial=w.syncDisplayArmedAt~=nil and t>=w.syncDisplayArmedAt and t-w.syncDisplayArmedAt<500
      local progressing=g.bridgePresent and g.bridgeFresh and (g.bridgeCode==1 or
        (initial and g.bridgeCode==0 and (bit(d.boxStatus,5) or (w.boxHome~=nil and w.boxDims~=nil))))
      if progressing then status,fill,ink="ARMED - MANUAL",col.gray,col.white
      else status,fill,ink="BOX SYNC REQUIRED",col.darkAmber,col.amber end
    end
  end
  rect(w,14,46,772,54,fill)
  text(w,400,45,status,ink,740,47,"center")
  compass(w,d);map(w,d);metrics(w,d)
  line(w,14,450,786,450,col.grid)
  text(w,18,459,d.lat and string.format("LAT %.6f   LON %.6f",d.lat,d.lon) or "LAT --   LON --",col.muted,455,20)
  text(w,400,459,"LIVE TELEMETRY",col.green,245,20,"center")
  text(w,784,459,"v0.16 LIVE",col.muted,135,20,"right")
end
local function diagnostic(w,d)
  readBridgeDiagnostics(w)
  local g=w.dbg
  local function yn(v) if v==nil then return "--" end;return v and "YES" or "NO" end
  local function val(v) return v==nil and "--" or tostring(v) end
  local function flag(n) if d.boxStatus==nil then return "--" end;return bit(d.boxStatus,n) and "1" or "0" end
  local function hex(v) return v~=nil and string.format("0x%X",v) or "--" end
  local function row(x,y,label,value)
    text(w,x,y,label,col.muted,185,w.s<0.8 and 19 or 26)
    text(w,x+185,y,tostring(value),col.white,205,w.s<0.8 and 19 or 26)
  end
  text(w,15,9,"GPSLive v0.16 - RF2 BRIDGE DEBUG",col.amber,770,35)
  text(w,15,48,g.stage or "STARTING",col.cyan,770,35)
  line(w,15,85,785,85,col.edge)
  row(15,94,"GPST raw / fresh",val(d.rawGPST).." / "..yn(d.gpstFresh))
  row(15,122,"ARM raw / fresh",val(d.rawARM).." / "..yn(d.armFresh))
  row(15,150,"Armed / sats",yn(d.armed).." / "..val(d.sats))
  row(15,178,"GPS / hdg ready",yn(d.gpsReady).." / "..yn(d.headingReady))
  row(15,206,"Box status",hex(d.boxStatus))
  row(15,234,"Dirty / home valid",flag(2).." / "..flag(4))
  row(15,262,"Armed MSP bit",flag(5))
  row(15,290,"RF2 bridge / fresh",yn(g.bridgePresent).." / "..yn(g.bridgeFresh))
  row(15,318,"Mailbox mask / dims",hex(g.bridgeMask).." / "..yn(w.boxDims~=nil))
  row(15,346,"Home cached",yn(w.boxHome~=nil))
  row(15,374,"Home lat",fmt(g.homeLat,"%.7f"))
  row(15,402,"Home lon / hdg",g.homeLon and string.format("%.7f / %.2f",g.homeLon,g.homeHeading or 0) or "--")
  line(w,400,90,400,432,col.edge)
  row(415,94,"GET BOX / HOME",g.boxReq.." / "..g.homeReq)
  row(415,122,"ACK requests",g.ackReq)
  row(415,150,"TX frames",g.txFrames)
  row(415,178,"MSP RX frames",g.rxFrames)
  row(415,206,"Replies complete",g.responses)
  row(415,234,"Timeouts / errors",g.timeouts.." / "..g.errors)
  row(415,262,"Bridge state",g.bridgeState)
  row(415,290,"Bridge epoch",val(g.bridgeEpoch))
  row(415,318,"RF2 heartbeat",val(g.bridgeHeartbeat))
  row(415,346,"Shared dims",g.bridgeMask and bit(g.bridgeMask,0) and "VALID" or "--")
  row(415,374,"Shared home",g.bridgeMask and bit(g.bridgeMask,1) and "VALID" or "--")
  row(415,402,"RSSI",getRSSI and val(getRSSI()) or "--")
  line(w,15,437,785,437,col.edge)
  text(w,15,446,"Bridge diagnostic: "..g.bridgeState,g.bridgeCode==0 and col.green or col.amber,455,26)
  text(w,785,446,"Waypoint ACK: "..yn(d.waypointAck),d.waypointAck==true and col.green or d.waypointAck==false and col.amber or col.muted,290,26,"right")
end
local function sendHeartbeat(w,t)
  if w.bus and (not w.lastHeartbeat or t<w.lastHeartbeat or t-w.lastHeartbeat>=20) then
    if w.bus:send(MB.HEARTBEAT,{t+1}) then w.lastHeartbeat=t end
  end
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
    sendHeartbeat(w,getTime())
    return
  end
  -- Clear entire current buffer to avoid letterbox remnants on other radios.
  lcd.drawFilledRectangle(0,0,w.width,w.height,col.bg)
  -- Read the per-widget EdgeTX setting; no source edits or radio restart
  -- are needed when switching between the map and diagnostics.
  -- EdgeTX calls update() when the radio setting changes. Re-read the numeric
  -- BOOL as a safeguard for radios that recreate the options table on refresh.
  w.debugMode=debugEnabled(w.options)
  if w.debugMode then diagnostic(w,d) else dashboard(w,d) end
  if w.bus then
    local t=getTime()
    local p=w.waypoint
    if not w.debugMode and d.armed==true and d.mode==6 and d.waypointDirty and p and
      w.renderedToken==p.token and w.consumedToken~=p.token then
      if w.bus:send(MB.CONSUMED,{p.id,p.lat,p.lon,p.alt,p.token,t+1}) then
        w.consumedToken=p.token;w.lastHeartbeat=t
      end
    else sendHeartbeat(w,t) end
  end
end
return {name=NAME,options=options,create=create,update=update,background=background,refresh=refresh}
