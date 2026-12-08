std_msgs/Header header
string frame_id
int32 width
int32 height
int32 depth
float32 resolution
ugv_nav4d_ros2/TravPatch[] patches
# For rebuilding the planner's TravMap3d exactly (area exploration): the map's number (it counts
# the planner's map updates), its grid and the grid's origin (local frame, as in maps::grid).
uint64 map_id
int32 num_cells_x
int32 num_cells_y
geometry_msgs/Pose local_frame
