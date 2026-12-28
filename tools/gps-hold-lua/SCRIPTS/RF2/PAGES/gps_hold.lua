-- GPL-3.0-or-later. Native RF2 scrollable configuration page.
local api = rf2.useApi("mspGpsHold")
local template = rf2.executeScript(rf2.radio.template)
local x, line = template.margin, template.lineSpacing
local y = rf2.radio.yMinLimit - template.tableSpacing.header
local fields, labels, data, original = {}, {}, {}, {}
local page = {title="RF GPS Hold v0.7", fields=fields, labels=labels, readOnly=true, gpsHold=true}
local function heading(t)
    y = y + line
    labels[#labels+1] = {t=t, x=x, y=y}
end
local status = {value="Reading..."}
y = y + line
fields[1] = {x=x,y=y,data=status,readOnly=true}
-- Single version-checked GPS Hold and throttle transaction.
for gi,g in ipairs(api.groups) do
    data[gi]={}
    for i,f in ipairs(g.fields) do
        data[gi][i]={min=f.min,max=f.max,scale=1,unit=f.unit.." ("..f.min.."-"..f.max..")"}
    end
end
local function field(gi,i)
    local f=api.groups[gi].fields[i]
    y=y+line
    fields[#fields+1]={t=f.title,x=x,y=y,sp=x+template.listSpacing.field,w=78,data=data[gi][i],readOnly=true}

end
local sections={"Mode & Activation","Sensor Fusion","Position & Velocity Gains","Motion Limits","Collective & Recovery","Throttle Settings"}
for _,section in ipairs(sections) do
    heading(section)
    local order={"braking_accel_max_x10","braking_accel_min_x10","braking_jerk_x10","slew_accel_x10","slew_accel_time_x10","slew_accel_jerk_x10","slew_decel_x10","slew_decel_time_x10","slew_decel_jerk_x10"}
    local shown={}
    if section=="Motion Limits" then
        for _,key in ipairs(order) do
            for i,f in ipairs(api.groups[1].fields) do
                if f.key=="gps_hold_"..key then field(1,i);shown[i]=true end
            end
        end
    end
    for i,f in ipairs(api.groups[1].fields) do if f.section==section and not shown[i] then field(1,i) end end
end
local generation, busy = 0, false
local function finish(msg, ok)
    busy=false
    status.value=msg
    page.readOnly=not ok
    for i=2,#fields do fields[i].readOnly=not ok end
    rf2.onPageReady(page)
end
function page:read()
    if busy then return end
    busy=true
    generation=generation+1
    local token=generation
    page.readOnly=true
    for i=2,#fields do fields[i].readOnly=true end
    local function fail()
        if token~=generation then return end
        for _,group in ipairs(data) do for _,d in ipairs(group) do d.value=nil end end
        finish("Need GPS Hold v0.7 / link",false)
    end
    local function nextGroup(gi)
        if token~=generation then return end
        if gi>#api.groups then finish("Disarm before Save",true); return end
        api.read(api.groups[gi],function(values)
            if token~=generation then return end
            original[gi]=values
            for i,v in ipairs(values) do data[gi][i].value=v end
            nextGroup(gi+1)
        end,fail)
    end
    nextGroup(1)
end
function page:write()
    if busy or page.readOnly then return end
    busy=true
    generation=generation+1
    local token=generation
    local wanted, changed = {}, {}
    local sent=false
    local function done(ok, msg)
        if token~=generation then return end
        busy=false
        if not ok and sent then
            page.readOnly=true
            for i=2,#fields do fields[i].readOnly=true end
        end
        status.value=msg
        rf2.gpsHoldSaveResult(page,ok,msg)
    end
    for gi,g in ipairs(api.groups) do
        wanted[gi]={}
        for i,d in ipairs(data[gi]) do
            wanted[gi][i]=d.value
            if d.value~=original[gi][i] then changed[gi]=true end
        end
        if not api.encode(g,wanted[gi]) then done(false,"Invalid value / min-max / AUX"); return end
    end
    if not next(changed) then done(true,"No changes"); return end
    rf2.setWaitMessage("Saving - keep disarmed")
    local function fail() done(false,sent and "Save uncertain; power cycle" or "Disarm / check link") end
    local function matches(a,b)
        for i,v in ipairs(a) do if v~=b[i] then return false end end
        return true
    end
    local function verify(gi, afterCommit)
        if token~=generation then return end
        if gi>#api.groups then
            if afterCommit then original=wanted; done(true,"Saved and verified")
            else
                api.disarmed(function()
                    if token~=generation then return end
                    sent=true
                    api.commit(wanted,function() verify(1,true) end,fail)
                end,fail)
            end
            return
        end
        api.read(api.groups[gi],function(v)
            if token~=generation then return end
            if not matches(v,afterCommit and wanted[gi] or original[gi]) then
                if not afterCommit then
                    page.readOnly=true
                    for i=2,#fields do fields[i].readOnly=true end
                    done(false,"Settings changed; reopen page")
                else fail() end
                return
            end
            verify(gi+1,afterCommit)
        end,fail)
    end
    api.disarmed(function() verify(1,false) end,fail)
end
function page:unload()
    generation=generation+1
    busy=false
    rf2.mspQueue:clear()
end
return page
