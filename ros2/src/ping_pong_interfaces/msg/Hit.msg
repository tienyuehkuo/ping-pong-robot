# How the racket should meet the ball, as far as the newest flight tells. This is only the moment of
# the hit, and not how the racket gets there.
# Sent after every flight. If flights come faster than plans, only the newest gets one. A newer hit
# replaces all older ones.

# stamp: the stamp of the flight that this hit answers. frame_id: "table".
std_msgs/Header header

uint8 PLANNED=0
uint8 NO_FLIGHT=1      # It is not known what the ball is doing.
# The ball should be hit at the top of its bounce on our side, but
uint8 NEVER_THERE=2    # it flies away from us, or is already past the top,
uint8 NO_BOUNCE=3      # it does not bounce on our side,
uint8 BOUNCED_TWICE=4  # it has already bounced there twice,
uint8 TOO_LOW=5        # or the top is too low.
uint8 NO_SHOT=6        # No hit would send the ball over the net to the target.
uint8 status

# The fields below mean something only when the status is PLANNED.

# The moment of the hit. The racket has this place, facing and velocity then.
builtin_interfaces/Time hit_time
# The place on the racket that touches the ball, in metres.
geometry_msgs/Point position
# Straight out of the side that hits the ball, with length 1.
geometry_msgs/Vector3 facing
# In metres per second.
geometry_msgs/Vector3 velocity

# Where the ball should go after the hit, every 0.01 seconds and at the landing, which is the last.
geometry_msgs/Point[] return_path
builtin_interfaces/Time landing_time
