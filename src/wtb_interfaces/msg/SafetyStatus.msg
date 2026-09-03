std_msgs/Header header

uint8 OK=0
uint8 DEGRADED=1
uint8 HOLD_REQUIRED=2
uint8 ABORT_REQUIRED=3

uint8 level

uint32 ODOM_TIMEOUT=1
uint32 CLOUD_TIMEOUT=2
uint32 TARGET_INVALID=4
uint32 CONTROLLER_STALE=8
uint32 MODE_MISMATCH=16

uint32 reason_mask

string detail
