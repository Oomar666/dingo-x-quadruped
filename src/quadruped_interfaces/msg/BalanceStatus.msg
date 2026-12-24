# Active balance controller telemetry and support polygon stability margin.
std_msgs/Header header
bool stabilization_enabled
bool contact_reflex_enabled
float64 roll_rad
float64 pitch_rad
float64 roll_cmd_rad
float64 pitch_cmd_rad
float64 stability_margin_m                 # Signed distance from CoM projection to support polygon edge (m)
uint8 stance_leg_count
