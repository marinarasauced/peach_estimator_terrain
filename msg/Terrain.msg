# This contains the height map of the terrain in the world frame.
# The grid is aligned with the world x and y axes.

std_msgs/Header header

float32 origin_x
float32 origin_y
float32 spacing
uint32 columns
uint32 rows
float32[] heights
