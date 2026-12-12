# hl_perception

`hl_object_pose_source` publishes the seeded P1 box on `/hl/objects` from simulator ground truth or ArUco markers with depth.

**Status:** P1 sources implemented. The fiducial source is measured against simulator truth on every detection; the 50-seed mission campaign is in progress.

The fiducial pipeline detects DICT_4X4_50 markers in the RGB image, uses depth and camera intrinsics to recover the marker position, then composes the marker-to-box transform from the scenario catalogue. It publishes position and yaw error samples on `/hl/perception/pose_error`. Static P1 camera transforms use the latest TF because Gazebo image stamps can lead the bridged TF stream.

**Later:** P2: learned source (optional).

See [architecture.md §11](../../docs/architecture.md#11-ros-2-package-layout) and the [roadmap](../../docs/roadmap.md).
