# A single OSM road segment, snapshotted from RoadGraph at publish time.
# All geometry is in the "map" frame (same frame as RoadGraph / matched_pose).
#
# This is provided for the convenience of downstream consumers (e.g. future
# planning nodes) that may not want to load the OSM file / instantiate their
# own RoadGraph. road_association.py itself uses `segment_id` to re-query its
# own RoadGraph instance directly, treating these fields as a convenience
# cache rather than a source of truth.

int32 segment_id

geometry_msgs/Point start_point
geometry_msgs/Point end_point
geometry_msgs/Point midpoint

float32 heading      # radians, map frame
float32 length       # metres
