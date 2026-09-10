# Structured version of the internal LocalNetwork object already built by
# osm_context's BFS. Published as data (not just markers) so downstream
# nodes (road_association, and later planning/decision nodes) can consume
# it directly instead of re-deriving it from RViz visualization or
# re-running the graph traversal.

std_msgs/Header header          # frame_id = "map", stamp = time of BFS result

int32 current_segment           # segment robot is currently on (== /matched_segment_id)

RoadSegment[] visible_segments       # every segment discovered by the BFS
int32[] visible_intersections        # segment IDs that are intersection nodes
