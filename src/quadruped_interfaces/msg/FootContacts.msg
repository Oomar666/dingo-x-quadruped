# Debounced foot ground-contact states and touchdown reflex flags in leg order [fl, fr, rl, rr].
std_msgs/Header header
bool[4] in_contact                         # Debounced binary ground contact per leg
float64[4] normal_force_n                  # Estimated vertical GRF (N); 0.0 if binary switch only
bool[4] early_touchdown                    # True if contact detected during late swing phase
bool[4] late_touchdown                     # True if no contact detected past expected touchdown
float64[4] contact_z_estimate              # Estimated ground height in base_link frame (m)
