# This contains the diagnostic report of one terrain estimator publish cycle.

std_msgs/Header header

bool initialized
float64 duration                        # Wall-clock time of the integrate and publish cycle in seconds.

float64 innovation_norm
float64 innovation_covariance_trace
float64 nis                             # Normalized innovation squared sum.
uint32 nis_dimensions                   # Degrees of freedom of nis (accepted).
float64 state_covariance_trace

uint32 accepted
uint32 rejected

uint64 steps
uint64 updates
uint64 resets

float64 coverage                        # Fraction of grid cells with valid height estimates.
uint32 known_cells
uint32 filled_cells
float64 mean_state_variance
float64 mean_innovation
float64 rms_innovation
float64 mean_innovation_variance

uint32 initialized_cells
uint32 replaced_cells
uint32 cleared_cells
uint64 depth_frames
uint64 cloud_frames
uint64 robot_points
