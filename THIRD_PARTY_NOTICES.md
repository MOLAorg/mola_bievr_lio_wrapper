# Third-party notices

This repository is a [MOLA](https://github.com/MOLAorg/mola) wrapper around **BIEVR-LIO**.
The code under `third_party/` is vendored from the upstream project below. None of it is
original work of this repository's author, and none of it was modified.

## BIEVR-LIO

- Upstream: https://github.com/ethz-asl/BIEVR-LIO
- Commit pinned: `c604b70c762ac160ea89296c74f870d0b2287bfe` (2026-12-20)
- License: **BSD 3-Clause**, Copyright (c) 2026, Autonomous Systems Lab, ETH Zurich. Full
  text in `third_party/bievr_lio/LICENSE`.
- Vendored, **unmodified**: the sources and headers of its core, `BIEVR/src/` and
  `BIEVR/include/`, and `config/params.yaml`, which a test compares with the settings of
  this wrapper.
- Not vendored: the ROS 1 and ROS 2 interfaces, the loader of its configuration files
  (`config_loader.h`), the configuration files of each sensor, the CMake, Docker and CI
  files, and the figures. `core/src/Driver.cpp` (this repository's own code) feeds the core
  the way upstream's offline node does, so no upstream source had to change. Two headers of
  this repository help with that: `core/src/UpstreamLog.h`, included by the build before
  each upstream source that writes to the log, sends upstream's messages to the wrapper, and
  `core/src/UpstreamMap.h` reads the map, for which upstream has no accessor.

If you use BIEVR-LIO in your work, please cite its authors' paper: P. Pfreundschuh, T. Tuna,
C. Le Gentil, R. Siegwart, C. Cadena, H. Oleynikova, "BIEVR-LIO: Robust LiDAR-Inertial
Odometry through Bump-Image-Enhanced Voxel Maps", Robotics: Science and Systems, 2026,
doi:10.15607/RSS.2026.XXII.049.

Some of the vendored files are, or derive from, the work of others:

### Levenberg-Marquardt optimizer, from DLIO and nano_gicp

- Files: `BIEVR/src/ls_optimizer.cpp` and `BIEVR/include/bievr_lio/ls_optimizer.h`. The
  first one states that it "builds upon the code used in the nanogicp module in DLIO",
  without its notice, which is given here.
- Origin: https://github.com/vectr-ucla/direct_lidar_inertial_odometry,
  `nano_gicp/lsq_registration`, which is in turn an adaptation of
  [fast_gicp](https://github.com/SMRT-AIST/fast_gicp).
- DLIO is under the **MIT** license, Copyright (c) Kenny J. Chen, Ryan Nemiroff, and Brett T.
  Lopez. Full text in `third_party/licenses/DLIO.txt`.
- The files of nano_gicp in DLIO carry the **BSD 3-Clause** license of fast_gicp, Copyright
  (c) 2020, SMRT-AIST, and the notice of the VECTR Lab, UCLA. Full text in
  `third_party/licenses/nano_gicp.txt`.

### log++

- File: `BIEVR/include/bievr_lio/log++.h`. License: **BSD 3-Clause**, Copyright 2022,
  Autonomous Systems Lab, ETH Zurich, 4c3y (https://github.com/4c3y). Full text in the file.

### Timing

- Files: `BIEVR/src/timing.cpp` and `BIEVR/include/bievr_lio/timing.h`. License:
  **Apache-2.0**, Copyright (C) 2012-2013 Simon Lynen, ASL, ETH Zurich, Switzerland. Notice in
  the files, which say that they are adapted from sm_timing, of Paul Furgale's Schweizer
  Messer.

### unordered_dense

- Files: `BIEVR/include/unordered_dense/`, version 4.8.1 of
  https://github.com/martinus/unordered_dense. License: **MIT**, Copyright (c) 2022 Martin
  Leitner-Ankerl. Full text in the files.

## Not vendored

BIEVR-LIO's core also uses Eigen (MPL-2.0), oneTBB (Apache-2.0) and Ceres Solver 2.2 (BSD
3-Clause) with glog (BSD 3-Clause), taken from the system.

## Licensing note

The BSD 3-Clause, MIT and Apache-2.0 licenses are compatible with combination into this
repository's GPL-3.0 work.
