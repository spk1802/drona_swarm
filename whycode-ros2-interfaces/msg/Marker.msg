int8 id                         # ID
int32 size                      # in pixels (total: outer + inner)
int32 outer_size                # outer segment size in pixels
int32 inner_size                # inner segment size in pixels
float32 u                       # camera coordinates
float32 v                       # camera coordinates
float32 angle                   # rotation around surface normal
geometry_msgs/Pose  position    # pose
geometry_msgs/Vector3 rotation  # euler angles roll, pitch, yaw
int32 maxx                      # bounding box max x
int32 maxy                      # bounding box max y
int32 minx                      # bounding box min x
int32 miny                      # bounding box min y