# Raw feedback from one leg's hardware (M3508 P19 + C620 over CAN, latch solenoid).
# The simulator publishes this today; a CAN/STM32 bridge node publishes it on the real robot.
std_msgs/Header header
float32 position        # m   leg extension u (+ = leg extended = body raised), 0 = standing
float32 velocity        # m/s
float32 torque          # N.m at the M3508 output shaft (from C620 current)
bool motor_enabled      # C620 is driving the motor
bool latch_engaged      # pin is in a hole (spring-loaded; the solenoid pulls it out)
bool latch_jammed       # solenoid was told to release but the pin is loaded/stuck
