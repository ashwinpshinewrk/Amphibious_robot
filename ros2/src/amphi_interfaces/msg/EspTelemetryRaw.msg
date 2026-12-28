# Failsafe reason bitmask constants
uint8 FAILSAFE_NONE = 0
uint8 FAILSAFE_CMD_TIMEOUT = 1
uint8 FAILSAFE_RC_OVERRIDE = 2
uint8 FAILSAFE_LEAK = 4
uint8 FAILSAFE_LOW_BATTERY = 8

uint32 seq
float32 left_wheel_speed
float32 right_wheel_speed
float32[3] accel
float32[3] gyro
float32[3] mag
float32 battery_voltage
uint8 failsafe_reason
bool leak
bool rc_active
