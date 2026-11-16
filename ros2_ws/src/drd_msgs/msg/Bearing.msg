# One detection by one drone's camera: a line of sight from where the drone believes it is.
# Each drone sends these to the master at 10-30 Hz (slide 6), stamped with its own GNSS time.
std_msgs/Header header             # stamp = exposure time (GNSS time), frame_id = map (ENU)
uint8 observer                     # drone index, 0 = master
geometry_msgs/Point origin         # camera position as the drone believes it (GNSS/RTK)
geometry_msgs/Vector3 direction    # unit line of sight in map ENU
float64 sigma_angle                # rad, 1 sigma, horizontal (azimuth) axis: heading, gimbal, boresight, centroid
float64 sigma_angle_v              # rad, 1 sigma, vertical (elevation) axis: gimbal, boresight, centroid (0: same as sigma_angle)
float64 sigma_centroid             # rad, 1 sigma of the per-frame (white) part: detection centroid (0: unknown)
float64 sigma_origin_h             # m, 1 sigma horizontal origin error (GNSS)
float64 sigma_origin_v             # m, 1 sigma vertical origin error (GNSS)
float64 sigma_time                 # s, 1 sigma time-sync error
float64 size_px                    # measured target extent in pixels (noisy; gives a coarse range)
float64 ifov                       # rad per pixel of the camera mode used (wide / mid zoom)
float64 u                          # px right of the image centre
float64 v                          # px above the image centre
