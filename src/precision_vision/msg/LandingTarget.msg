# Timestamp and frame of the original image, not detection time.
std_msgs/Header header
bool detected
bool metric_valid
int32[] ids
# Measured raw (u,v) pairs in ids order, 4 canonical ArUco corners per id.
# Present only for a valid metric observation. Never contains inferred tags.
float64[] corners_px
# Image coordinates in pixels. du/dv = target minus calibrated principal point
# (or the geometric image centre if uncalibrated). Right/down are positive.
float64 u
float64 v
float64 du
float64 dv
# Vector from the camera optical centre to the board origin, metres, right/down/forward.
geometry_msgs/Point center_camera
float64 reprojection_px
# single_satellite means a provisional extrapolation. Never acquire or descend on it.
string reason
