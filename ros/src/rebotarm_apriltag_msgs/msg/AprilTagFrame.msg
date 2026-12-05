std_msgs/Header header
string family
bool frame_valid
uint32 image_width
uint32 image_height
# Empty on a valid frame if no tag was found, or whenever frame_valid=false.
AprilTagDetection[] detections
