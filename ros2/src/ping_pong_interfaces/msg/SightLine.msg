# What one camera saw of the ball in one picture. All cameras share one topic.
# Sent for every picture, so silence means the observer has stopped.

# stamp: the middle of the picture's exposure. frame_id: "table".
std_msgs/Header header

# Which camera, such as "camera_1". Only for people and calibration: the line itself says enough
# to find the ball.
string camera

uint8 NOT_FOUND=0
uint8 FOUND=1
uint8 AMBIGUOUS=2  # More than one thing looked like the ball.
uint8 status

# The camera's position, in metres.
geometry_msgs/Point origin

# The fields below mean something only when status is FOUND.

# From the camera toward the ball, with length 1.
geometry_msgs/Vector3 direction

# Where the ball was in the picture, for calibration and the camera view.
float32 pixel_x
float32 pixel_y
float32 radius_px
