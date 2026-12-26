# peach_estimators_terrain

![Ubuntu](https://img.shields.io/badge/Ubuntu-26.04-E95420?logo=ubuntu&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS_2-Lyrical-22314E?logo=ros&logoColor=white)
![C++](https://img.shields.io/badge/C++-20-00599C?logo=cplusplus&logoColor=white)
![License](https://img.shields.io/badge/License-MIT-yellow)

Robot-centric 2.5D elevation map estimator from 3D lidar or depth camera and odometry.
It fuses height observations into a world-aligned sliding grid, removes points on the robot body and legs, and publishes `peach_estimators_terrain/msg/Terrain` and `peach_estimators_terrain/msg/Diagnostic`.

![Terrain elevation map](docs/images/terrain.gif)

*Figure 1 : Unitree Go2 walking on smooth terrain (left) alongside the live elevation map in the `newtonian` viewer (right), fused from a 10 Hz 3D lidar (`101 × 101` grid, `0.04 m` spacing).
Measured cells are colored from blue (below the ground under the base) through cyan, green, and yellow to red (above the ground under the base) ; gray cells are unmeasured or occluded and filled from neighboring measured cells.*

## License

This package is released under an [MIT license](LICENSE).

Authors : [Marina Nelson](https://github.com/marinarasauced)
Maintainer : Marina Nelson, marinarasauced@outlook.com

Most of this package was developed with the assistance Google's Gemini 4 Neon.
All AI contributions were reviewed, tested, and applied by the author.

## Contents

- [Requirements](#requirements)
- [Installation](#installation)
- [Usage](#usage)
- [Configurations](#configurations)
- [References](#references)

## Requirements

| Component                    | Version tested |
| ---------------------------- | -------------- |
| ROS 2                        | Lyrical        |
| CMake                        | >= 3.28        |
| C++                          | C++20          |
| `ament_cmake_gtest` (tests)  | ROS 2 Lyrical  |
| `newtonian` venv (optional)  | Python 3.14    |

## Installation

Place the package in your ROS 2 workspace, install dependencies with `rosdep`, and build with `colcon`:

```zsh
cd ~/ros2_ws
rosdep install --from-paths src/peach_estimators_terrain --ignore-src -r -y
python3 -m colcon build --symlink-install --packages-select peach_estimators_terrain
source install/setup.zsh
```

To register the package in an `orchard` `blueprint.yaml`:

```yaml
- name: peach_estimators_terrain
  path: ros2_ws/src/estimators/peach_estimators_terrain
```

To build and run the unit tests:

```zsh
python3 -m colcon test --packages-select peach_estimators_terrain --event-handlers console_direct+
python3 -m colcon test-result --all --verbose
```

## Usage

Run on the real Unitree Go2 (uses wall time by default):

```zsh
ros2 launch peach_estimators_terrain terrain.launch.py config:=unitree_go2
```

Run with the `newtonian` simulator (enable `/clock` time and match the simulator namespace):

```zsh
ros2 launch peach_estimators_terrain terrain.launch.py config:=newtonian_go2 namespace:=unitree_go2 use_sim_time:=true
```

Run with a custom parameter file:

```zsh
ros2 launch peach_estimators_terrain terrain.launch.py config:=/path/to/parameters.yaml
```

## Configurations

| File                       | Target                | Sensor poses & odometry variance notes                                                                                     |
| -------------------------- | --------------------- | -------------------------------------------------------------------------------------------------------------------------- |
| `config/unitree_go2.yaml`  | Unitree Go2 hardware  | Camera at `x = 0.30 m`, L1 lidar at `z = -0.046825 m` (`go2_description`) ; `use_odometry_z_variance: false` for drift     |
| `config/newtonian_go2.yaml`| `newtonian` simulator | Camera at `x = 0.35 m`, L1 lidar at `z = -0.10 m` (clears `go2.xml` housing) ; `use_odometry_z_variance: true` for noise   |

Keep `use_odometry_z_variance: false` with odometry estimators whose vertical variance grows
unbounded over time, and set it to `true` for bounded white-noise pose covariance (such as
`newtonian`'s `SensorOdometry`).

## References

- Fankhauser et al., *Robot-Centric Elevation Mapping with Uncertainty Estimates*, CLAWAR, 2014.
  [doi:10.1142/9789814623353_0051](https://doi.org/10.1142/9789814623353_0051) — sliding
  robot-centric grid and height-variance propagation (`map.cpp`, `projection.cpp`).
- Fankhauser et al., *Probabilistic Terrain Mapping for Mobile Robots with Uncertain Localization*,
  IEEE RA-L, 2018. [doi:10.1109/LRA.2018.2849506](https://doi.org/10.1109/LRA.2018.2849506) —
  visibility clean-up (`ElevationMap::clear_ray`).
- Miki et al., *Elevation Mapping for Locomotion and Navigation Using GPU*, IROS, 2022.
  [doi:10.1109/IROS47612.2022.9981507](https://doi.org/10.1109/IROS47612.2022.9981507) —
  under-base initialization, minimum-neighbor fill, and visibility clean-up.
- Nguyen et al., *Modeling Kinect Sensor Noise for Improved 3D Reconstruction and Tracking*, 3DIMPVT,
  2012. [doi:10.1109/3DIMPVT.2012.84](https://doi.org/10.1109/3DIMPVT.2012.84) — quadratic axial and
  linear lateral depth camera noise model (`NoiseParameters`).
- Telea, *An Image Inpainting Technique Based on the Fast Marching Method*, Journal of Graphics
  Tools, 2004. [doi:10.1080/10867651.2004.10487596](https://doi.org/10.1080/10867651.2004.10487596) —
  breadth-first ring order for hole filling (`ElevationMap::fill`).
