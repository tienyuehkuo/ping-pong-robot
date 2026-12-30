# Where and how a returned ball should land, in the robot's table frame. Send it whenever the aim
# changes. It holds until the next one, and never changes a hit that is already planned.

# The place on the table, in metres. It must be on the opponent's half, where x is positive.
float64 x
float64 y

# How long after the hit it should land. Longer means higher. The planner takes longer if the ball
# would not clear the net. It refuses a target above the longest flight in its settings.
float64 flight_time_s

# In radians per second. For a ball that flies straight ahead, y is topspin and z is sidespin that
# curves it left. A racket cannot give every spin, so this is a wish.
geometry_msgs/Vector3 spin
