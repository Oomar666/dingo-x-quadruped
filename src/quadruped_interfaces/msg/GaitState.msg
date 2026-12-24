# Current gait scheduler state and per-leg phase information in leg order [fl, fr, rl, rr].
std_msgs/Header header
uint8 MODE_STAND = 0
uint8 MODE_CRAWL = 1
uint8 MODE_TROT = 2
uint8 MODE_CROUCH = 3
uint8 MODE_ESTOP = 4
uint8 mode
float64 cycle_phase                        # Normalized gait phase [0.0, 1.0)
float64[4] leg_phase                       # Per-leg phase [0.0, 1.0)
bool[4] expected_stance                    # Nominal scheduler stance flag per leg
float64 gait_frequency_hz
float64 duty_factor
