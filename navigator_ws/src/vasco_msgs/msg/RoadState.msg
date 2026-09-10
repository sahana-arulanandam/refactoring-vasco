uint8 STATUS_NOT_OBSERVED=0
uint8 STATUS_PARTIAL=1
uint8 STATUS_MATCHED=2

std_msgs/Header header

int32 segment_id

uint8 status
float32 confidence

geometry_msgs/Pose[] centreline

float32[] s_knots
float32[] lateral_offsets

bool is_current_segment

geometry_msgs/Pose matched_pose
float32 matched_s
float32 distance_to_segment_end

int32[] predecessor_segments
int32[] successor_segments
