# Limits of the motors, estimated from ESC feedback
#
# An RPM controlled ESC silently falls behind its setpoint when the battery voltage is not enough for the commanded RPM.
# This is the highest RPM each motor can reach right now, estimated from the RPM and duty cycle that the ESC reports,
# and the maximum motor command that the control allocation uses because of it. The index is the motor number - 1.
#
# Published by: control_allocator, only if CA_RPM_SAT_EN is enabled
# Subscribed by: logger

uint64 timestamp # [us] Time since system start

uint8 NUM_MOTORS = 12 # Same as NUM_CONTROLS in ActuatorMotors

float32[12] rpm_ceiling # [rpm] [@invalid NaN If the motor does not exist] Highest RPM the motor can reach, filtered (CA_RPM_SAT_TAU). 1.5 times the maximum RPM of the ESC if the motor is nowhere near a limit
float32[12] rpm_ceiling_raw # [rpm] [@invalid NaN If there is no usable ESC report] Same from the latest ESC report alone, without filter and bounds
float32[12] command_max # [-] [@range 0, 1] [@invalid NaN If the motor does not exist] Maximum motor command used by the allocation

uint16 limited # Bitmask of motors with command_max below 1: the ESC feedback is lowering the maximum
uint16 saturated # Bitmask of motors whose command reached command_max at any time since the last message
uint16 feedback_timeout # Bitmask of motors without a new ESC report for 0.1 s, their limit is being released
