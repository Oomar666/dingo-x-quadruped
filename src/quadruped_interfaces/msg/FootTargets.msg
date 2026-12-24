# Target foot positions and stance flags for all 4 legs in canonical order [fl, fr, rl, rr].
std_msgs/Header header
geometry_msgs/Point[4] foot_positions      # Target foot sphere centers in base_link frame (m)
bool[4] in_stance                          # True = stance leg, False = swing leg
float64[4] z_reflex_offset                 # Per-leg terrain-adaptation vertical offset (m)
