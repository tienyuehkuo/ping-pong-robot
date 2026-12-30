# Where an arm's racket really is and how it moves. Sent for every measurement of the arm, so silence
# means that the arm is no longer measured.

# stamp: when the arm was measured. frame_id: "table".
std_msgs/Header header

# The middle of the side that hits the ball, in metres. As in the racket path, the racket's x axis
# points straight out of that side.
geometry_msgs/Pose pose
# In metres and radians per second, along the axes of the table.
geometry_msgs/Twist velocity
