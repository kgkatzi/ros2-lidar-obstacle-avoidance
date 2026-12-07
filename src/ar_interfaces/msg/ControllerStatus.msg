# Snapshot of the obstacle avoidance controller, published at the control rate.
#
# Distances are in metres, speeds in m/s and rad/s.
# +inf means "nothing detected"; -1.0 in scan_age means "no scan received yet".

std_msgs/Header header

uint8 STATE_CRUISING = 0       # path clear, driving forward (speed scaled by distance)
uint8 STATE_TURNING = 1        # obstacle ahead, rotating in place towards the freer side
uint8 STATE_BLOCKED = 2        # a full rotation found no free direction, robot is stopped
uint8 STATE_NO_DATA = 3        # no (or stale) scan, robot is stopped
uint8 STATE_INVALID_DATA = 4   # scan received but too few valid beams, robot is stopped

uint8 state
string state_name

float32 front_distance         # nearest obstacle inside the front sector
float32 nearest_distance       # nearest obstacle anywhere in the forward half-plane
float32 left_clearance         # mean (capped) free distance on the left side
float32 right_clearance        # mean (capped) free distance on the right side
float32 valid_ratio            # fraction of valid beams in the front sector, 0..1
float32 scan_age               # seconds since the last scan was received

float32 linear_cmd             # commanded forward speed [m/s]
float32 angular_cmd            # commanded yaw rate [rad/s], positive = counter-clockwise (left)
