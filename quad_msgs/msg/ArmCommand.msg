# This is a message of joint commands for an arm mounted on the quad. The order is J1 (base) to JN (wrist).
#
# Accurate timing information is stored in the header

std_msgs/Header header

# Commands
float64[] pos_setpoint # Position command for each joint
float64[] vel_setpoint # Velocity command at the target for each joint (empty == zero)
float64 duration # Time to reach the target in s (<= 0 lets the arm choose)
