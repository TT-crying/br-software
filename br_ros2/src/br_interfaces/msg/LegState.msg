# High-level state of one leg, published by leg_manager.
std_msgs/Header header
string name             # "front" | "rear"
float32 position        # m
float32 target          # m
float32 velocity        # m/s
float32 torque          # N.m
float32 torque_rated    # N.m (M3508 P19 continuous rating)
uint8 phase
uint8 PHASE_IDLE=0
uint8 PHASE_HOLDING=1     # motor takes the load before the latch is released
uint8 PHASE_UNLATCHING=2
uint8 PHASE_MOVING=3
uint8 PHASE_LATCHING=4
uint8 PHASE_FAULT=5
uint8 PHASE_UNPOWERED=6
bool latch_engaged
int8 latch_slot         # index into latch slots, -1 = not in a slot
bool motor_enabled
bool at_target
string fault
