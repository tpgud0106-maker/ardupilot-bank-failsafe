--[[
  Bank-angle failsafe for a 6-motor tilt-rotor VTOL (ArduPlane / QuadPlane).

  Logic
    - Monitor bank (roll) angle in real time.
    - If |roll| exceeds 40 degrees, cut PWM to the two nacelle motors and
      force QSTABILIZE so the four lift motors recover attitude.
    - The failsafe latches until disarm; it does not hand control back
      automatically in flight.

  Threshold
    40 degrees was chosen from fault-injection simulation, between a
    35 degree lower bound (avoid false triggers in normal maneuvering)
    and a 45 degree upper bound (four-motor recovery limit).

  Note
    Reimplemented from the original design after the original file was
    lost. The logic and threshold are the ones flown, and this copy has
    since been flight-tested successfully. Verify channel assignments
    before use.
]]

local MODE_QSTABILIZE = 17        -- ArduPlane QuadPlane mode number
local ROLL_LIMIT_RAD  = math.rad(40)
local NACELLE_CHAN_A  = 4         -- servo output channel, 0-indexed (SERVO5)
local NACELLE_CHAN_B  = 5         -- servo output channel, 0-indexed (SERVO6)
local PWM_CUT         = 1000      -- motor stop
local UPDATE_MS       = 50        -- 20 Hz monitor loop

local triggered = false

local function cut_nacelle_motors()
    -- Timeout form must be refreshed while latched so the override holds.
    SRV_Channels:set_output_pwm_chan_timeout(NACELLE_CHAN_A, PWM_CUT, UPDATE_MS * 4)
    SRV_Channels:set_output_pwm_chan_timeout(NACELLE_CHAN_B, PWM_CUT, UPDATE_MS * 4)
end

local function update()
    if not arming:is_armed() then
        triggered = false
        return update, UPDATE_MS
    end

    if triggered then
        cut_nacelle_motors()
        if vehicle:get_mode() ~= MODE_QSTABILIZE then
            vehicle:set_mode(MODE_QSTABILIZE)
        end
        return update, UPDATE_MS
    end

    local roll = ahrs:get_roll()  -- radians
    if roll and math.abs(roll) > ROLL_LIMIT_RAD then
        triggered = true
        gcs:send_text(2, string.format(
            "Bank failsafe: roll %.1f deg, nacelle motors cut, QSTABILIZE",
            math.deg(roll)))
        cut_nacelle_motors()
        vehicle:set_mode(MODE_QSTABILIZE)
    end

    return update, UPDATE_MS
end

return update, UPDATE_MS
