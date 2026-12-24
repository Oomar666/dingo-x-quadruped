# Desired body pose adjustment command expressed in nominal base_link frame.
std_msgs/Header header
float64 x_offset                           # Body longitudinal CoM shift (m)
float64 y_offset                           # Body lateral CoM shift (m)
float64 z_height                           # Target body height H (m), nominal 0.215
float64 roll                               # Target body roll compensation (rad)
float64 pitch                              # Target body pitch compensation (rad)
float64 yaw                                # Target body yaw trim (rad)
