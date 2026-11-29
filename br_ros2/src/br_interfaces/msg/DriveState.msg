# Mecanum drive state. Order everywhere: FL, FR, RL, RR.
std_msgs/Header header
float32[4] wheel_cmd    # rad/s commanded
float32[4] wheel_vel    # rad/s measured (encoder)
bool[4] wheel_loaded    # true if the wheel currently carries weight (sim truth; on the robot this needs an estimator)
