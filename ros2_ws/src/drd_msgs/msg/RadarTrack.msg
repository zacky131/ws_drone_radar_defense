# Ground radar track (slide 18): early cue, 1-4 s updates, latency of hundreds of ms.
std_msgs/Header header             # stamp = measurement time, frame_id = map (ENU)
uint32 track_id
geometry_msgs/Point position       # latest measurement, map ENU
geometry_msgs/Vector3 velocity     # from the track filter
float64[9] covariance              # position covariance (m^2), row-major, map ENU
float64 range                      # measured polar coordinates from the radar
float64 azimuth                    # rad, ENU (from +x, counter-clockwise)
float64 elevation                  # rad
float64 sigma_range                # m
float64 sigma_azimuth              # rad
float64 sigma_elevation            # rad
float64 r95                        # m, 95 % containment radius of this measurement
