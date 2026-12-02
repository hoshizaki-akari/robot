std_msgs/Header header

uint8 DISABLED=0
uint8 PRETENSION=1
uint8 TRACTION=2
uint8 RELEASING=3
uint8 DRAG=4
uint8 POSITIONING=5
uint8 UNLOADING=6
uint8 DIRECTION_SEARCH=7
uint8 HOLD_JOG=8

uint8 DIRECTION_CORRECTION_OFF=0
uint8 DIRECTION_CORRECTION_SHADOW=1
uint8 DIRECTION_CORRECTION_ACTIVE=2

uint8 mode
geometry_msgs/Vector3 locked_direction_base
float64 target_force_n
uint8 direction_correction_mode
geometry_msgs/Vector3 lateral_velocity_base
float64 linear_speed_mps
# HOLD_JOG uses a physical direction rather than a force-derived direction.
bool physical_jog_direction
