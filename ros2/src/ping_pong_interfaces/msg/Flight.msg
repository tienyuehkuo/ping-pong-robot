# What the ball is doing, as far as the sight lines tell.
# Sent for every sight line that found the ball. Between two sight lines, and when the ball is out
# of sight, the last flight still holds, unless something hits the ball.

# stamp: the time of the newest sight line so far. frame_id: "table".
std_msgs/Header header

# False before there are enough sight lines, after the ball was probably hit, and once it must have
# reached the floor.
bool known

# The fields below mean something only when the flight is known.

# The ball at the time of the stamp: metres, metres per second and radians per second.
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 spin

# How often the ball has bounced on our side, where x is negative, since this flight began. A ball
# may be hit after exactly one bounce. What is still to come is not counted.
uint32 bounces_on_our_side

# Where the ball will be if nobody hits it, every 0.01 seconds from the stamp on. It includes
# bounces on the table, and ends at the floor or after 2 seconds.
geometry_msgs/Point[] path
