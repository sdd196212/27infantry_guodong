std_msgs/Header header
bool tracking
string id
int32 armors_num
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
float64 yaw
float64 v_yaw
float64 radius_1
float64 radius_2
float64 dz

# Predicted aim point after bullet flight time, expressed in the target frame.
geometry_msgs/Point predicted_position
float64 fly_time
int32 predicted_armor_index

# True only in stable TRACKING state; serial fire control may open the fire window.
bool fire_ready
