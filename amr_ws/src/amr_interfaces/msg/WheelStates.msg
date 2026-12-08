# Wheel feedback, drive node -> diff_drive_odom (spec §2.1 /wheel_states, 100 Hz).
# Position from 6064h, velocity from 606Ch, read from the drives themselves (D-2).
std_msgs/Header header
float64 left_pos_rad
float64 right_pos_rad
float64 left_vel_rad_s
float64 right_vel_rad_s
bool left_valid
bool right_valid
# Raw signed 6064h counters in DRIVER terms (unified plan §7.2, commissioning):
# the pure blind-run library measures encoders on these, never on rounded radians.
int32 left_counts
int32 right_counts
bool counts_valid
float64 counts_per_wheel_rev   # 608Fh x gear / 6091h at arm time; 0 = unknown
# Measured drive effort in DRIVER terms (2026-12-03, logs only, nothing decides on these):
# 606Ch motor r/min and 6077h torque in % of rated (0.1 % resolution). NaN = stale or unknown.
float32 left_motor_rpm
float32 right_motor_rpm
float32 left_torque_pct
float32 right_torque_pct
