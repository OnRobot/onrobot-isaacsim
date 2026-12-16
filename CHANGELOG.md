# Changelog

## v1.2.0

* License the 2FG7, 2FG14, RG2, RG6 and RG2-FT simulation assets under
  CC BY 4.0. The software license stays BSD 3-Clause.
* Add RG2-FT motion and fingertip sensing in Isaac Sim 6.2, including
  closing force after contact, IMU tilt and a grip-and-lift example. Fingertip
  forces and torques use the measurement axes of the finger marked L or R.
* Run conventional 2FG and RG motion with the supplied controllers. Select
  stock finger configurations, and use the revised mass properties and contact geometry.
* Keep the normal Quick Changer by default or remove its robot-side half.
  Try the dual-gripper, HEX and angle-bracket mounting scenes.
* For evaluation: run unloaded three-finger motion, inspect the vacuum tools
  or measure a simulated wrench on a fixed-base HEX.

## v1.1.0

This release updates the existing assets for SimReady and Isaac Sim 6.1.

* Record an interface revision for each model alongside its SimReady package version. ROS can then use compatible asset updates without a new ROS release.
* Support Isaac Sim 6.1.
* Package each gripper with metadata and thumbnails; entry points are now `assets/onrobot_<model>/simready_usd/onrobot_<model>.usda`.
* Include NVIDIA's bill of materials and validation and benchmark reports in each model package.
* Remove local import-history paths from geometry files without changing the models.

## v1.0.0

* Initial release
