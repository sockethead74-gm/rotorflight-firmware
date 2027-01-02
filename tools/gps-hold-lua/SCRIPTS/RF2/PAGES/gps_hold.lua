-- GPL-3.0-or-later. Native RF2 scrollable configuration page.
local api = rf2.useApi("mspGpsHold")
local template = rf2.executeScript(rf2.radio.template)
local x, line = template.margin, template.lineSpacing
-- RF2's LVGL renderer multiplies x coordinates by 1.75, and field
-- widths by screenMult. Reserve separate space for the number and suffix.
local isLvgl = lvgl ~= nil
local xScale = isLvgl and 1.75 or 1
local wScale = isLvgl and (rf2.radio.screenMult or 1) or 1
local screenW = LCD_W or 480
local valueX = math.floor(screenW * 0.36 / xScale)
local valueW = math.floor(screenW * 0.16 / wScale)
local unitX = math.ceil(screenW * 0.54 / xScale)
local minX = math.ceil(screenW * 0.70 / xScale)
local maxX = math.ceil(screenW * 0.84 / xScale)
local y = rf2.radio.yMinLimit - template.tableSpacing.header
local fields, labels, data, original = {}, {}, {}, {}
local page = {title="GPS Hold v0.19a", fields=fields, labels=labels, readOnly=true, gpsHold=true}
-- Only the GPS-specific LVGL renderer uses the fixed header.
if isLvgl and lvgl.PAGE_BODY_HEIGHT and lvgl.SCROLL_OFF then
    page.gpsSticky = {
        line = line, x = x, columns = {{"Value",valueX},{"Units",unitX},{"Min",minX},{"Max",maxX}},
        sections = {},
    }
end
local function heading(t)
    if page.gpsSticky then
        y = y + line
        page.gpsSticky.sections[#page.gpsSticky.sections+1] = {title=t, y=y}
        return
    end
    y = y + line
    labels[#labels+1] = {t=t, x=x, y=y}
    y=y+line
    for _,h in ipairs({{"Value",valueX},{"Units",unitX},{"Min",minX},{"Max",maxX}}) do
        labels[#labels+1]={t=h[1],x=h[2],y=y}
    end
end
local status = {value="Reading..."}
y = y + line
fields[1] = {x=x,y=y,data=status,readOnly=true}
-- Single version-checked GPS Hold and throttle transaction.
for gi,g in ipairs(api.groups) do
    data[gi]={}
    for i,f in ipairs(g.fields) do
        -- RF2 displays value/scale; keep the raw integer for MSP and
        -- integer-sized edit steps (mult defaults to 1).
        local scale=string.match(f.unit or "", " x10$") and 10 or (f.scale or 1)
        data[gi][i]={min=f.min,max=f.max,scale=scale,unit=""}
    end
end
-- Shorten only the longest captions, leaving the firmware keys unchanged.
local captions = {
    gps_hold_slew_tracking_tolerance_pct="Tracking tolerance",
    gps_hold_align_collective_start_deg="Align coll start",
    gps_hold_align_collective_full_deg="Align coll full",
    gps_hold_baro_drift_tau_s="GPS alt tau (0=off)",
    gps_hold_max_horz_slew_velocity_x10="Max horz slew vel",
    gps_hold_max_vert_slew_velocity_x10="Max vert slew vel",
    gps_hold_min_vert_slew_velocity_x_10="Min vert slew vel",
    gps_hold_rotor_radius_mm="Effective rotor radius",
}
local function field(gi,i)
    local f=api.groups[gi].fields[i]
    y=y+line
    fields[#fields+1]={t=captions[f.key] or f.title,x=x,y=y,sp=valueX,w=valueW,data=data[gi][i],readOnly=true}
    local unit=string.match((string.gsub(f.unit or "", " x10$", "")), "^%s*(.-)%s*$")
    local scale=data[gi][i].scale
    local function rangeValue(raw)
        return scale==100 and string.format("%.2f",raw/scale) or scale==10 and string.format("%.1f",raw/scale) or tostring(raw)
    end
    labels[#labels+1]={t=unit,x=unitX,y=y,bold=false}
    labels[#labels+1]={t=rangeValue(f.min),x=minX,y=y,bold=false}
    labels[#labels+1]={t=rangeValue(f.max),x=maxX,y=y,bold=false}

end
local sections={"Mode & Activation","Sensor Fusion","Position Control","Motion Limits","Heli Model","Collective & Recovery","Throttle Settings"}
for _,section in ipairs(sections) do
    heading(section)
    local order={"braking_accel_max_x10","braking_accel_min_x10","braking_time_ms","braking_jerk_x10","min_brake_speed_x10","max_entry_angle_deg","thrust_trim_gain_pct","slew_horz_accel_x10","slew_horz_accel_time_x10","slew_horz_accel_jerk_x10","slew_horz_decel_x10","slew_horz_decel_time_x10","slew_horz_decel_jerk_x10","slew_vert_accel_x10","slew_vert_accel_time_x10","slew_vert_accel_jerk_x10","slew_vert_decel_x10","slew_vert_decel_time_x10","slew_vert_decel_jerk_x10"}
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
        finish("Need GPS Hold v0.19a / link",false)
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
