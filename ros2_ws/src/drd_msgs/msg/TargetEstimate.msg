# Master's estimate of the hostile target: a track (EKF) and the latest fix (snapshot).
std_msgs/Header header             # stamp = time the track is predicted to, frame_id = map
bool valid                         # a track exists
uint8 host                         # drone running this fusion (the current master); also its heartbeat

# track: constant-velocity EKF over all measurements, predicted to the stamp. Used for pointing
# and station keeping. Its covariance treats slowly varying biases as noise, so it is optimistic.
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
float64[9] covariance              # position covariance (m^2), row-major

# fix: the latest bearings of all observers (and the radar) triangulated at one instant. Its
# covariance is the deck's per-fix error budget; r50/r90/r95 are its containment radii.
bool fix_valid
string source                      # "radar", "bearing" or "bearing+radar"
builtin_interfaces/Time fix_stamp
geometry_msgs/Point fix_position
float64[9] fix_covariance            # m^2, row-major, map ENU (the covariance r50/r90/r95 come from)
float64 r50                        # m
float64 r90
float64 r95
float64 r95_bearing                # m, fix from bearings only (NaN if < 2 observers)
float64 r95_bearing_radar          # m, fix from bearings + radar (NaN if not both)
float64 r95_radar                  # m, latest radar measurement alone (NaN if none)

uint8 n_observers                  # drones whose bearings are in the fix
uint32 updates                     # measurements fused into the track
uint32 rejected                    # failed the innovation gate
uint32 late                        # arrived after the replay window, dropped
