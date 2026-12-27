std_msgs/Header header

# Marker ids, in the same order as poses and corners.
int64[] marker_ids

# Pose of each marker in the frame given by header.frame_id (camera optical frame).
geometry_msgs/Pose[] poses

# Four image corners per marker, flattened: marker i owns corners[4*i:4*i+4].
# Coordinates are pixels in the image that produced this message.
geometry_msgs/Point[] corners
