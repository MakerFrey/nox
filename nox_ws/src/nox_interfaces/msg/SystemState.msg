std_msgs/Header header
uint8 MODE_IDLE=0
uint8 MODE_STAND_READY=1
uint8 MODE_TELEOP=2
uint8 MODE_AUTONOMOUS_SLAM=3
uint8 MODE_EMERGENCY_DAMP=4

uint8 current_mode
string mode_name
bool is_simulation
float32 battery_voltage
float32 battery_percentage
bool xt16_online
bool l1_online
bool camera_online
bool ukf_converged