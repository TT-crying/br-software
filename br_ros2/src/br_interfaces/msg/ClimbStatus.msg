std_msgs/Header header
string state            # IDLE | RUNNING | DONE | FAILED | CANCELED
string plan
string phase            # human readable description of the current plan step
uint32 step
uint32 total
float32 progress        # 0..1
float32 elapsed         # s
float32 estimated_total # s, from the plan
string[] expected_loaded
string message
