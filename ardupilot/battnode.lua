-- Feeds the measurements of battnode into the battery monitor of ArduPilot.
--
-- ArduPilot forwards a BATTERY_STATUS message from another component to the ground station,
-- but does not use it itself. This script takes the message and hands it to a battery monitor
-- of the type "Scripting", so that the values are logged and the battery failsafes can use them.
--
-- All scripts of an autopilot share one MAVLink queue. Do not run this script together with another
-- one that calls mavlink:receive_chan(), they would take each other's messages.
--
-- Parameters: SCR_ENABLE = 1, BATT_MONITOR = 29, then reboot.
-- Copy this file to APM/scripts on the SD card of the autopilot.

local BATTERY_STATUS_ID = 147
local BATTNODE_COMPONENT = 180 -- MAV_COMP_ID_BATTERY
local BATTERY_INDEX = 0 -- 0 is the monitor that is set up with BATT_*

-- The message arrives as the C structure mavlink_message_t, its payload starts at byte 13.
local PAYLOAD = 13
local VOLTAGE_UNKNOWN = 65535
local CURRENT_UNKNOWN = -1
local STATE_UNHEALTHY = 6 -- MAV_BATTERY_CHARGE_STATE_UNHEALTHY

mavlink:init(5, 1)
mavlink:register_rx_msgid(BATTERY_STATUS_ID)

-- The name of this parameter changed in ArduPilot 4.7.
local own_system = param:get("MAV_SYSID") or param:get("SYSID_THISMAV")

local function handle(message)
    local system, component, message_id = string.unpack("<BBI3", message, 8)
    if message_id ~= BATTERY_STATUS_ID then
        return
    end
    -- Another aircraft on the same radio network may have a battnode too.
    if system ~= own_system or component ~= BATTNODE_COMPONENT then
        return
    end
    local millivolt = string.unpack("<H", message, PAYLOAD + 10)
    local centiampere, id = string.unpack("<hB", message, PAYLOAD + 30)
    if id ~= 0 then
        return
    end
    local charge_state = string.unpack("<B", message, PAYLOAD + 40)
    local faults = string.unpack("<I4", message, PAYLOAD + 50)

    local state = BattMonitorScript_State()
    if millivolt == VOLTAGE_UNKNOWN then
        state:healthy(false) -- the node runs, but its sensor does not answer
    else
        -- A fault means that the current is above the range, "unhealthy" also that no pack is there.
        state:healthy(faults == 0 and charge_state ~= STATE_UNHEALTHY)
        state:voltage(millivolt * 0.001)
        if centiampere ~= CURRENT_UNKNOWN then
            state:current_amps(centiampere * 0.01)
        end
        -- The charge used is left out on purpose. ArduPilot then adds up the current itself, and
        -- the sum survives a restart of the node in flight.
    end
    battery:handle_scripting(BATTERY_INDEX, state)
end

function update()
    -- Without new messages nothing is handed over, and ArduPilot reports the monitor
    -- as unhealthy after 5 seconds.
    local message = mavlink:receive_chan()
    while message do
        handle(message)
        message = mavlink:receive_chan()
    end
    return update, 100
end

gcs:send_text(6, "battnode: script started")
return update()
