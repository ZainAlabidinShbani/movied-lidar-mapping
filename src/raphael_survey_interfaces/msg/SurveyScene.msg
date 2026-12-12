# One committed map state. All components use header.frame_id.
std_msgs/Header header
uint64 map_revision
nav_msgs/OccupancyGrid occupancy
nav_msgs/Path trajectory
sensor_msgs/PointCloud2 cloud
