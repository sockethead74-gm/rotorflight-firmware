local lvglHelper = rf2.executeScript("LVGL/helper")
local saving = false

local function show(page)
    lvgl.clear()

    local function formatVal(val, field)
        if field.data.scale then
            val = val / field.data.scale
            val = math.floor(val*100 + 0.5) / 100
        end
        if (field.data.scale or 1) <= 1 then
            val = math.floor(val)
        end

        return tostring(val) .. ((field.data and field.data.unit) or "")
    end

    local function fieldIsButton(f)
        -- TODO: refactor
        return f.t and string.sub(f.t, 1, 1) == "[" and not f.data
    end

    local children = {}
    for i = 1, #page.labels do
        local label = page.labels[i]
        children[#children + 1] = {
            type = "label",
            x = label.x,
            y = label.y + 3,
            --text = label.t, -- no updates
            text = function() return label.t end, -- does update
            font = (not (label.bold == false)) and BOLD or 0
        }
    end

    local screenMult = rf2.radio.screenMult or 1

    for i = 1, #page.fields do
        local field = page.fields[i]
        if field.t then
            children[#children + 1] = {
                type = "label",
                x = field.x,
                y = field.y,
                text = field.t,
            }
        end

        if fieldIsButton(field) then
            children[#children + 1] = {
                type = "button",
                x = field.x,
                y = field.y,
                w = (field.w or 200) * screenMult,
                text = function()
                    local s = string.gsub(field.t, "[%[%]]", "") -- remove brackets around [button]
                    return  s
                end,
                press = function()
                    if field.preEdit then field.preEdit(field, page) end
                end,
            }
        elseif field.data and field.data.value ~= nil and type(field.data.value) == "string" then
            local child
            if field.readOnly then
                if i ~= 1 or field.data.value ~= "Disarm before Save" then
                    child = {
                        type = "label",
                        x = field.sp or field.x,
                        y = field.y + 3,
                        text = field.data.value,
                    }
                end
            else
                child = {
                    type = "textEdit",
                    x = field.sp or field.x,
                    y = field.y,
                    w = (field.w or 125) * screenMult,
                    value = field.data.value,
                    length = field.data.max or 10,
                }
            end

            children[#children + 1] = child
        elseif field.data and field.data.value ~= nil and type(field.data.value) == "number" then
            local child
            if field.readOnly then
                child = {
                    type = "label",
                    x = field.sp or field.x,
                    y = field.y + 3,
                    text = function()
                        return formatVal(field.data.value, field)
                    end,
                }
            elseif type(field.data.table) == "table" then
                local choiceTable = lvglHelper.toChoiceTable(field.data.table, field.data.max + 1)
                --rf2.print("Choice with value: " .. tostring(field.data.value))
                child = {
                    type = "choice",
                    --title = "todo",
                    values = choiceTable.values,
                    x = field.sp or field.x,
                    y = field.y,
                    w = (field.w or 100) * screenMult,
                    get = function() return choiceTable:getChoiceKey(field.data.value) end,
                    set = function(val)
                        field.data.value = choiceTable:getOriginalKey(val)
                        if field.postEdit then
                            field:postEdit(page)
                        end
                    end,
                }
            else
                child = {
                    type = "numberEdit",
                    x = field.sp or field.x,
                    y = field.y,
                    w = (field.w or 75) * screenMult,
                    get = function()
                        return field.data.value / (field.data.mult or 1)
                    end,
                    set = function(val)
                        local newVal = math.ceil(val * (field.data.mult or 1))
                        if field.change then
                            field:change(newVal, page)
                        end
                        field.data.value = newVal
                        --rf2.print("Value after editing: %s", tostring(field.data.value))
                    end,
                    display = function(val)
                        return formatVal(val * (field.data.mult or 1), field)
                    end,
                }
                if field.data.min then child.min = field.data.min / (field.data.mult or 1) end
                if field.data.max then child.max = field.data.max / (field.data.mult or 1) end
            end

            children[#children + 1] = child
        end
    end

    -- Columns remain above the current section; later section headings
    -- are ordinary rows in the scrolling list.
    local sticky = page.gpsSticky
    local rowHeight = sticky.line * 1.75
    local headerHeight = math.ceil(rowHeight)
    local bodyHeight = lvgl.PAGE_BODY_HEIGHT
    local scrollY = 0
    local sections = sticky.sections
    local reminderOnly = page.fields[1].data.value == "Disarm before Save"
    local originY = sections[1].y + (reminderOnly and sticky.line or -sticky.line)
    local function rowY(y)
        return (y - originY) * 1.75
    end
    for _, child in ipairs(children) do
        child.x = child.x * 1.75
        child.y = rowY(child.y)
        -- The first section is already displayed in the sticky row.
        if not reminderOnly and child.y >= rowHeight*2 then
            child.y = child.y - rowHeight
        end
    end
    local function sectionY(section)
        return rowY(section.y) - (reminderOnly and 0 or rowHeight)
    end
    for i = 2, #sections do
        local section = sections[i]
        children[#children+1] = {
            type="label", x=sticky.x*1.75, y=sectionY(section)+3,
            font=BOLD, text=function()
                return scrollY >= sectionY(section) and "" or section.title
            end,
        }
    end
    local function sectionTitle()
        local title = sections[1].title
        for i = 2, #sections do
            if scrollY < sectionY(sections[i]) then break end
            title = sections[i].title
        end
        return title
    end
    local fixed = {}
    for _, col in ipairs(sticky.columns) do
        fixed[#fixed+1] = {type="label", x=col[2]*1.75, y=3,
                           font=BOLD, text=col[1]}
    end
    fixed[#fixed+1] = {type="label", x=sticky.x*1.75, y=3,
                      font=BOLD, text=sectionTitle}
    fixed[#fixed+1] = {
        type="box", x=0, y=headerHeight, w=LCD_W, h=bodyHeight-headerHeight,
        scrollDir=lvgl.SCROLL_VER, scrollBar=true, borderPad=0,
        scrolled=function(_, y) scrollY=math.max(0,y) end,
        children=children,
    }

    local subtitle = rf2.executeScript("F/getLvglSubtitle", page.title) -- EdgeTX < 2.11.4 don't support functions as argument for subtitle

    local lyt = {
        {
            type = "page",
            title = "Rotorflight " .. rf2.luaVersion,
            subtitle = subtitle,
            icon = rf2.baseDir .. "rf2.png",
            back = function()
                if page.back then
                    page.back()
                end
            end,
            scrollDir = lvgl.SCROLL_OFF,
            scrollBar = false,
            children = fixed
        }
    }

    if page.isReady and not page.readOnly then
        saving = false
        lyt[#lyt + 1] = {
            type = "label",
            x = LCD_W - 245 * screenMult,
            y = 13 * screenMult,
            text = "Disarm to Save",
            color = WHITE,
        }
        lyt[#lyt + 1] = {
            type = "button",
            x = LCD_W - 100 * screenMult,
            y = 5 * screenMult,
            w = 95 * screenMult,
            h = 34 * screenMult,
            text = "Save",
            active = function()
                return not saving
            end,
            press = function()
                saving = true
                page:write()
            end,
        }
    end

    lvgl.build(lyt)
end

return { show = show }
