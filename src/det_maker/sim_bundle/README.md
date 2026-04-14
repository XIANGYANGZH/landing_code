This directory vendors the minimum local PX4 SITL and Gazebo assets needed by the
current `simulation` branch.

Contents:
- `models/`: imported PX4 Gazebo models required by `landing_zxy`
- `px4_sitl/bin/px4`: compiled PX4 SITL binary
- `px4_sitl/etc/`: PX4 runtime init scripts and airframes
- `px4_sitl/build_gazebo-classic/`: only the Gazebo plugins and local shared libs
  required by the imported models

Project-local assets that remain outside this directory:
- `gazebo/landing_board_zxy`
- `gazebo/worlds/landing_zxy_board.world`

The startup scripts under `sh/` now prefer this local bundle automatically.
