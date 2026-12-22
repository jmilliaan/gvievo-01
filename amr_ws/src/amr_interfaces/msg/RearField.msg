# /amr/rear/field: the rear lidar's study fields, evaluated in software from Ethernet scan data
# (amr_base.rear_fields, 2026-12-22). NOT A SAFETY FUNCTION, no PL. Missing data reads occupied.
uint8 TURNING=0
uint8 STRAIGHT=1
std_msgs/Header header
bool occupied          # the active field; true also while data_ok is false
bool data_ok           # false: no, stale, frozen or unusable scan, or too few good ones since
uint8 field            # the active field
bool straight_occupied # each field on its own, whichever is active: a stop waits for the field that
bool turning_occupied  # caused it, and the active one can change while the AGV stands
float32 hitch_max_deg  # the largest AGV-to-trolley angle still possible (estimate from the wheels)
uint16 beams           # the widest run of neighbouring beams inside the field, last scan
float32 nearest_m      # its nearest beam, from the scanner; NaN = none
float32 bearing_deg    # where that beam points in the AGV frame: 90 left, 180 back, -90 right; NaN = none
string detail          # why data_ok is false
