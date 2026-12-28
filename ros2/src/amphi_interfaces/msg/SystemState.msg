uint8 MODE_STOPPED = 0
uint8 MODE_MANUAL = 1
uint8 MODE_AUTO = 2

uint8 MEDIUM_LAND = 0
uint8 MEDIUM_WATER = 1

uint8 control_mode
uint8 medium
bool estop_latched
bool link_ok
uint8 failsafe_reason
float32 battery_voltage
bool leak
bool rc_active
bool gps_ok
string warning_text
