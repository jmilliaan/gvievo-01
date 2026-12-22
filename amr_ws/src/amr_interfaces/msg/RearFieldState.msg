# /amr/rear/field (rear-lidar-brief, 2026-12-22). The rear software monitoring field, evaluated from
# the rear scanner's Ethernet data. NOT a safety function and never a permission: "not occupied" does
# not mean clear to move. Missing, stale or invalid data always reads occupied.
uint8 CASE_TURNING=1
uint8 CASE_STRAIGHT=2
std_msgs/Header header
uint8 field_case         # which field is evaluated; TURNING whenever the hitch angle is not sure
bool occupied            # debounced; true also while data_ok is false
bool data_ok             # a fresh, complete scan is being evaluated
bool warning             # occupied, in AUTO and moving: what the operator is told
float32 hitch_min_deg    # bounds of the estimated AGV minus trolley 1 heading, positive = left turn
float32 hitch_max_deg
uint16 beams             # longest run of neighbouring beams inside the field, last scan
float32 nearest_m        # nearest beam of that run, from the scan centre; NaN when there is none
float32 nearest_agv_deg  # its direction in the AGV frame: 90 = left, 180 = straight back, 270 = right
string detail            # why data_ok is false, for the screen
