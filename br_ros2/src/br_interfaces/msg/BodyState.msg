# Chassis state relative to the terrain. The simulator is the source today;
# on the real robot a state estimator (leg encoders + ToF + IMU) must fill this in.
std_msgs/Header header
float32 x               # m   chassis datum along the terrain (world x)
float32 y
float32 yaw
float32 height          # m   body height H above the start floor (0 = standing on the floor)
float32 pitch           # rad chassis pitch, nose up positive (non-zero on a ramp)
float32 terrain_height  # m   terrain height under the chassis datum
string[] loaded         # supports carrying weight, subset of FW RW FC RC
float32[4] load_n       # N on FW, RW, FC, RC
float32 com_x           # m   centre of mass, world x
float32 margin_front    # m   COM to the front-most loaded support (stable if > 0)
float32 margin_rear     # m   rear-most loaded support to COM (stable if > 0)
bool stable
float32 clearance_min   # m   smallest clearance of any chassis part to the terrain
string clearance_part
bool blocked            # drive is blocked by terrain (collision)
string blocked_by
