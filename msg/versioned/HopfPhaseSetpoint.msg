# Independent Hopf phase for PHF in trajectory Offboard control.
# A finite phase is held within the active Offboard session. NaN selects the preset phase.
uint32 MESSAGE_VERSION = 0

uint64 timestamp # time since system start (microseconds)
float32 phase_rad # Phase about the commanded body z-axis relative to the north-pole section, in radians
