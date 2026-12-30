-- Mock EdgeTX APIs; verifies callback execution, drawing bounds, audio transitions,
-- multiple radio sizes, and rate-limiting. Does not emulate EdgeTX instruction quotas.
local script=arg[1]
-- Model the restricted EdgeTX string environment: no string metatable,
-- and optionally no gsub function either.
debug.setmetatable("",nil)
if arg[2]=="no-gsub" then string.gsub=nil end
BOOL=1;SOLID=255;DOTTED=85
XXLSIZE=4;DBLSIZE=8;MIDSIZE=16;SMLSIZE=32;TINSIZE=64
CENTER=256; RIGHT=512
local now=0
local boundsW,boundsH=800,480
local frames,draws,voice,tones=0,0,0,0
local labels,measurements={},0
local positions={}
local dottedCount,gridCount=0,0
local headingAbove=false
local maxInstructions=0
local lastVoice,lastTone
function getTime() return now end
local voiceEvents,toneEvents={},{}
function playFile(path)
  assert(string.match(path,"^/WIDGETS/GPSLive/voice/[a-z]+%.wav$"))
  voiceEvents[#voiceEvents+1]=path
  voice=voice+1
end
function playTone(f,d,p)
  assert((f==700 or f==1800) and d==60 and p==0)
  toneEvents[#toneEvents+1]=f
  tones=tones+1
end
VALUE=1
local sensors={}
local names={"GPS","Hdg","ARM","Alt","GSpd","B%","Cell","Sats","RQly","tx-voltage","GPST"}
local ids={}
for i,v in ipairs(names) do ids[v]=i end
function getFieldInfo(name)
  if sensors[name] then return {id=ids[name]} end
end
function getSourceValue(id)
  local s=sensors[names[id]]
  if s then return s[1],s[2],s[3] end
end
local function set(name,v,current,fresh)
  sensors[name]={v,current~=false,fresh~=false}
end
local function point(x,y)
  assert(x>=-1 and x<=boundsW and y>=-1 and y<=boundsH,
   "point outside display: "..x..","..y.." at "..boundsW.."x"..boundsH)
end
local function dimensions(x,y,w,h) assert(w>0 and h>0);point(x,y);point(x+w,y+h);draws=draws+1 end
local function fontsize(f)
  local heights= boundsW>=800 and {[4]=48,[8]=34,[16]=28,[0]=24,[32]=22,[64]=15} or {[4]=30,[8]=22,[16]=18,[0]=14,[32]=12,[64]=9}
  return heights[f%256] or heights[0]
end
lcd={
  RGB=function(r,g,b) return (r*65536+g*256+b)*65536 end,
  sizeText=function(str,f) measurements=measurements+1;local h=fontsize(f);return math.floor(#str*h*.52+.5),h end,
  drawText=function(x,y,str,f)
    local hh=fontsize(f);local count=utf8 and utf8.len(str) or #str;local ww=math.floor(count*hh*.52+.5)
    local a=f%65536
    if math.floor(a/CENTER)%2==1 then x=x-math.floor(ww/2)
    elseif math.floor(a/RIGHT)%2==1 then x=x-ww end
    dimensions(x,y,ww,hh);labels[str]=true;positions[str]={x=x,y=y,w=ww,h=hh}
    if string.match(str,"^%d%d%d°$") and x<boundsW/4 then
      local scale=math.min(boundsW/800,boundsH/480)
      local offset=math.floor((boundsH-480*scale)/2+.5)
      assert(y+hh<=offset+163*scale,"heading overlaps compass marker")
      headingAbove=true
    end
  end,
  drawFilledRectangle=dimensions,drawRectangle=dimensions,
  drawLine=function(x,y,x2,y2,pattern,color)
    point(x,y);point(x2,y2);draws=draws+1
    if pattern==DOTTED then dottedCount=dottedCount+1 end
    if color==(54*65536+82*256+100)*65536 then gridCount=gridCount+1 end
  end,
  drawCircle=function(x,y,r) point(x-r,y-r);point(x+r,y+r);draws=draws+1 end,
  drawFilledCircle=function(x,y,r) point(x-r,y-r);point(x+r,y+r);draws=draws+1 end,
  drawFilledTriangle=function(x,y,x2,y2,x3,y3) point(x,y);point(x2,y2);point(x3,y3);draws=draws+1 end,
}

local function close(a,b) assert(math.abs(a-b)<0.05,tostring(a).." vs "..tostring(b)) end
for _,size in ipairs({{800,480},{480,272},{640,360},{160,80}}) do
  LCD_W,LCD_H=size[1],size[2];boundsW,boundsH=LCD_W,LCD_H
  now=0;sensors={};labels={};voiceEvents={};toneEvents={}
  local widget=assert(loadfile(script))()
  assert(widget.name=="GPSLive" and #widget.options==0)
  local w=widget.create({w=LCD_W,h=LCD_H,x=0,y=0},{Decl=0})
  local function frame()
    now=now+20;labels={};positions={};dottedCount=0;gridCount=0
    local count=0
    debug.sethook(function()
      count=count+100
      if count>20000 then error("mock refresh exceeds 20k instruction budget") end
    end,"",100)
    widget.refresh(w,0)
    debug.sethook()
    maxInstructions=math.max(maxInstructions,count)
    frames=frames+1
  end
  local function label(text)
    if LCD_W>=480 then assert(labels[text],"missing "..text) end
  end
  local function absent(text)
    if LCD_W>=480 then assert(not labels[text],"unexpected "..text) end
  end
  local function newWidget()
    return widget.create({w=LCD_W,h=LCD_H,x=0,y=0},{})
  end
  set("tx-voltage",8.1)
  frame()
  assert(not w.home and not w.model.heading and not w.model.armed)
  label("NO TELEMETRY");label("WAITING FOR GPS")
  absent("GPS POSITION");absent("WAITING TO ARM")
  -- FC has connected but GPS is unavailable or has insufficient satellites.
  set("ARM",0);set("GPS",{lat=40.123456,lon=-83.123456})
  set("Sats",3);set("Alt",13.4);set("GSpd",2.5)
  set("B%",72);set("Cell",3.95);set("RQly",100)
  frame();label("DISARMED");label("WAITING FOR GPS");assert(not w.model.lat)
  set("Sats",24);frame();label("WAITING FOR HEADING")
  set("Hdg",90);frame();label("WAITING TO ARM")
  assert(w.model.armed==false and not w.home)
  if LCD_W>=480 then
    for _,txt in ipairs({"13.4 m","2.5 m/s","72%","3.95 V","TX 8.1 V","LQ 100%","GPS 24 SAT","090°","FUEL","LIVE TELEMETRY","v0.6 LIVE"}) do label(txt) end
    local coords=positions["LAT 40.123456   LON -83.123456"]
    assert(coords and coords.y==positions["LIVE TELEMETRY"].y and coords.y==positions["v0.6 LIVE"].y)
    assert(coords.x+coords.w<=positions["LIVE TELEMETRY"].x,"footer overlap")
    local scale=math.min(LCD_W/800,LCD_H/480)
    local offset=math.floor((LCD_H-480*scale)/2+.5)
    assert(positions["DISARMED"].y==math.floor(offset+45*scale+.5),"banner position")
  end
  absent("GPS POSITION");absent("GPST NOT CONNECTED");absent("HOME --")
  -- ARM remains disarmed while current, despite nonfresh samples.
  set("ARM",0,true,false);frame();label("DISARMED")
  -- GPS and heading updates need not coincide exactly with the ARM packet.
  set("GPS",{lat=40.123456,lon=-83.123456},true,false)
  set("Hdg",90,true,false)
  -- Several seconds since the last fresh observations, but source is current.
  now=now+250;frame();label("WAITING TO ARM")
  -- A changed current ARM value can be observed between fresh windows.
  set("ARM",1,true,false);frame()
  assert(w.model.armed==true and w.home)
  local home=w.home
  assert(w.mapStep==nil or w.mapStep==5)
  label("5 m");label("40 x 25 m")
  if LCD_W>=480 then assert(gridCount==11 and dottedCount==1,"grid/crosshair count wrong") end
  set("ARM",1,true,false);frame();assert(w.home==home and w.model.armed)
  set("ARM",1);frame();assert(w.home==home)
  close(w.model.dist,0);assert(w.model.bearing==nil)
  local lat,lon=home.lat,home.lon
  set("GPS",{lat=lat,lon=lon+30/(111319.49*math.cos(lat*math.pi/180))})
  set("Hdg",270);frame()
  close(w.model.forward,30);close(w.model.right,0);close(w.model.dist,30);close(w.model.bearing,270)
  label("TAKEOFF REF 090°");label("30.0 m");label("HOME")
  if LCD_W>=250 then assert(w.mapStep==10,"30 m forward should select 10 m grid") end
  absent("HOME 270°");absent("GPS POSITION")
  set("GPS",{lat=lat-10/111319.49,lon=lon});frame()
  close(w.model.right,10);close(w.model.forward,0);close(w.model.bearing,0)
  -- GPS loss and recovery leave the captured home intact.
  set("GPS",{lat=lat,lon=lon},false,false);frame()
  assert(not w.model.lat and not w.model.dist and w.home==home);label("GPS LOST")
  set("GPS",{lat=lat-10/111319.49,lon=lon});frame();assert(w.home==home)
  -- First disarm latches WAS_EVER_ARMED. Rearm elsewhere retains original.
  set("ARM",2);frame();assert(w.home==home and w.model.armed==false)
  set("ARM",3);set("Hdg",0);frame();assert(w.home==home and w.home.heading==90)
  close(w.model.dist,10)
  -- Confirm loss of link neither clears home nor causes recapture.
  set("ARM",3,false,false);set("GPS",nil,false,false);frame()
  assert(w.home==home and w.model.armed==nil);label("GPS LOST")
  set("ARM",3);set("GPS",{lat=lat,lon=lon});frame();assert(w.home==home)
  set("ARM",2);frame();assert(w.home==home)
  -- A non-fresh zero must not reset the session.
  set("ARM",0,true,false);frame();assert(w.home==home)
  set("ARM",2);frame();assert(w.home==home)
  -- Battery exchange while radio stays powered. Observe fresh ARM = 0.
  set("ARM",nil,false,false);set("GPS",nil,false,false);set("Sats",nil,false,false)
  frame();assert(w.home==home)
  set("ARM",0);set("GPS",{lat=0,lon=0});set("Sats",0)
  frame();assert(not w.home and w.model.armed==false);label("WAITING FOR GPS")
  set("GPS",{lat=lat+0.001,lon=lon});set("Sats",20);set("Hdg",0);frame()
  label("WAITING TO ARM")
  set("ARM",1);frame();assert(w.home and w.home~=home and w.home.heading==0)
  close(w.home.lat,lat+0.001);close(w.model.dist,0)
  home=w.home
  -- Power loss before first disarm: fresh zero still identifies reset.
  set("ARM",1,false,false);frame();assert(w.home==home)
  set("ARM",0);frame();assert(not w.home)
  -- No home on invalid first capture, no delayed capture while airborne.
  set("ARM",1);set("GPS",{lat=0,lon=0});frame();assert(not w.home)
  label("WAITING FOR GPS")
  set("GPS",{lat=lat,lon=lon});frame();assert(not w.home);label("HOME NOT SET")
  -- A valid later disarm/rearm can establish the one home if never captured.
  set("ARM",2);frame();label("WAITING TO ARM")
  set("ARM",3);frame();assert(w.home and w.home.heading==0)
  -- Restarting the widget already armed must not establish a false home.
  w=newWidget();frame();assert(not w.home);label("HOME NOT SET")
  -- Link loss spans arming edge: no capture.
  set("ARM",2);frame();set("ARM",2,false,false);frame()
  set("ARM",3);frame();assert(not w.home)
  -- Background captures an authentic edge. Prearm flag does not affect logic.
  set("ARM",4);now=now+20;widget.background(w)
  set("ARM",5);now=now+20;widget.background(w);assert(w.home)
  home=w.home
  set("ARM",6);frame();assert(w.home==home)
  set("ARM",7);frame();assert(w.home==home)
  set("ARM",4);frame();assert(not w.home) -- new session, prearm bit set
  -- Current but long-unfresh GPS cannot create a home.
  set("GPS",{lat=lat,lon=lon},true,false)
  now=now+120;frame()
  set("ARM",5);frame();assert(w.model.armed==true and not w.home)
  set("GPS",{lat=lat,lon=lon});frame();assert(not w.home)
  -- Malformed ARM value cannot manufacture an arming edge.
  set("ARM",0.5);frame();assert(w.model.armed==nil)
  set("ARM",5);frame();assert(not w.home)
  -- Zoom hysteresis with a fresh home and heading due north.
  w=newWidget();set("ARM",0);set("GPS",{lat=lat,lon=lon});set("Hdg",0);frame()
  set("ARM",1);frame();assert(w.home)
  local function moveNorth(m)
    set("GPS",{lat=lat+m/111319.49,lon=lon});frame()
  end
  if LCD_W>=250 then
    assert(w.mapStep==5)
    moveNorth(17.4);assert(w.mapStep==5)
    moveNorth(17.6);assert(w.mapStep==10)
    moveNorth(17);assert(w.mapStep==10) -- below out threshold, above in threshold
    moveNorth(13);assert(w.mapStep==5)
    moveNorth(45);assert(w.mapStep==20)
    moveNorth(0);assert(w.mapStep==5)
    moveNorth(-2.4);assert(w.mapStep==5)
    moveNorth(-2.6);assert(w.mapStep==10)
    moveNorth(-2.1);assert(w.mapStep==10)
    moveNorth(-1.9);assert(w.mapStep==5)
    moveNorth(0);assert(w.mapStep==5)
    -- Test symmetric left/right and vertical tail clipping at the map edges.
    local function moveEast(m)
      set("GPS",{lat=lat,lon=lon+m/(111319.49*math.cos(lat*math.pi/180))});frame()
    end
    set("Hdg",90);moveEast(17.4);assert(w.mapStep==5)
    moveEast(17.6);assert(w.mapStep==10)
    moveEast(0);assert(w.mapStep==5)
    set("Hdg",270);moveEast(-17.4);assert(w.mapStep==5)
    moveEast(-17.6);assert(w.mapStep==10)
    moveEast(0);assert(w.mapStep==5)
  end
  -- Voice and tones must run even while the widget is hidden.
  assert(#voiceEvents==0 and #toneEvents==0)
  local function bg(value,step,current)
    set("GPST",value,current~=false,current~=false)
    now=now+(step or 70);widget.background(w)
  end
  bg(0);assert(#voiceEvents==0)
  bg(1);assert(voiceEvents[#voiceEvents]=="/WIDGETS/GPSLive/voice/align.wav")
  bg(-1);assert(#toneEvents==0)
  bg(-2);assert(voiceEvents[#voiceEvents]=="/WIDGETS/GPSLive/voice/brake.wav" and #toneEvents==0)
  bg(3);assert(voiceEvents[#voiceEvents]=="/WIDGETS/GPSLive/voice/hold.wav" and toneEvents[#toneEvents]==700)
  frame();label("POSITION HOLD")
  bg(-4);assert(voiceEvents[#voiceEvents]=="/WIDGETS/GPSLive/voice/slew.wav" and toneEvents[#toneEvents]==1800)
  frame();label("SLEW")
  bg(0);assert(voiceEvents[#voiceEvents]=="/WIDGETS/GPSLive/voice/off.wav" and #toneEvents==2)
  frame();label("OFF")
  local v,t=#voiceEvents,#toneEvents
  bg(nil,70,false);bg(3);assert(#voiceEvents==v and #toneEvents==t)
  bg(-3);assert(#toneEvents==t+1 and toneEvents[#toneEvents]==1800)
  bg(99);assert(w.model.mode==nil)
  bg(2);assert(#voiceEvents==v)
  -- Coalesce fast state changes, announce newest after the voice interval.
  bg(3,10);assert(#voiceEvents==v+1)
  bg(4,10);bg(2,10);assert(#voiceEvents==v+1)
  bg(2,70);assert(#voiceEvents==v+2 and voiceEvents[#voiceEvents]=="/WIDGETS/GPSLive/voice/brake.wav")
  -- Disarmed overrides an old active GPST reading.
  set("ARM",2);frame();assert(w.model.mode==0);label("DISARMED")
  if LCD_W>=250 then
    -- Synthetic CRSF MSP replies with the same framing as RF2; no real radio I/O.
    if not bit32 then bit32={bxor=function(a,b) local r,m=0,1 while a>0 or b>0 do if a%2~=b%2 then r=r+m end;a=math.floor(a/2);b=math.floor(b/2);m=m*2 end return r end} end
    local rx,buf,commands={}, {}, {}
    function crossfireTelemetryPush(typ,a)
      if typ==nil then return true end
      assert(typ==0x7C and a[1]==0xC8 and a[2]==0xEA)
      if math.floor(a[3]/16)%2==1 then buf={} end
      for k=4,#a do buf[#buf+1]=a[k] end
      if #buf>=5 and #buf>=5+buf[4]+256*buf[5] then
        local cmd=buf[2]+256*buf[3];commands[#commands+1]=cmd
        local result={}
        if cmd==0x4F0C then result={5,0,5,0,10,0,5,0,251,255,5,0}
        elseif cmd==0x4F0D then
          assert(#buf>=17)
          local armed=sensors["ARM"] and sensors["ARM"][1]==1
          set("GPST",16384+(armed and 48 or 32)*16)
        elseif cmd==0x4F0E then
          local function append32(v)
            if v<0 then v=v+4294967296 end
            for j=1,4 do result[#result+1]=v%256;v=math.floor(v/256) end
          end
          append32(401234560);append32(-831234560);result[#result+1]=40;result[#result+1]=35
        else error("unexpected MSP") end
        if cmd==0x4F0D then
          -- ACK completion is confirmed only by the FC dirty bit clearing;
          -- the transmitter deliberately does not wait for an MSP ACK reply.
          rx={}
        else
          rx={0xEA,0xC8,0x50,0,cmd%256,math.floor(cmd/256),#result,0}
          for _,v in ipairs(result) do rx[#rx+1]=v end
        end
      end
      return true
    end
    function crossfireTelemetryPop() if #rx==0 then return nil end;local r=rx;rx={};return 0x7B,r end
    w=newWidget();set("ARM",0);set("GPST",16384+36*16);set("Alt",0)
    for i=1,12 do frame() end
    assert(w.boxDims and w.boxDims.floor==-5 and #commands==2 and commands[1]==0x4F0C and commands[2]==0x4F0D)
    for i=1,10 do frame() end;assert(#commands==2,"periodic request")
    set("ARM",1);set("GPST",16384+52*16);set("Alt",0)
    for i=1,12 do frame() end
    assert(w.boxHome and math.abs(w.boxHome.heading-90)<0.01 and #commands==5 and
      commands[3]==0x4F0C and commands[4]==0x4F0E and commands[5]==0x4F0D)
    set("GPST",16384+17*16);frame();label("BOX ARMED")
    set("GPST",16384+18*16);set("Alt",2.5);frame();assert(w.model.boxSynced and w.model.alt==2.5);label("BOX ACTIVE")
    set("GPST",16384+19*16+11);set("Alt",6);frame();label("BOX VIOLATED");assert(voiceEvents[#voiceEvents]=="/WIDGETS/GPSLive/voice/boxviolated.wav")
    for i=1,10 do frame() end;assert(#commands==5,"unexpected armed MSP")
    set("GPST",16384+23*16);frame();assert(not w.model.boxSynced and #commands==5)
    set("GPST",nil,false,false);frame();assert(not w.model.boxSynced)
    crossfireTelemetryPush=nil;crossfireTelemetryPop=nil
  end
  print(string.format("%dx%d: PASS",LCD_W,LCD_H))
end
print("PASS: "..frames.." frames, peak mock refresh "..maxInstructions.." instructions")
