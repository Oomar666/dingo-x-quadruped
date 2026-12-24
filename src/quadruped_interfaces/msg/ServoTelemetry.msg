# Per-joint actuator telemetry in canonical 12-joint order [fl, fr, rl, rr] x [haa, hfe, kfe].
std_msgs/Header header
string[12] joint_names
float64[12] position_rad
float64[12] velocity_rads
float64[12] torque_nm
float64[12] current_a
float64[12] voltage_v
float64[12] temperature_c
bool[12] thermal_warning                   # True if RMS torque > 1.57 N*m or temp > 65 C
