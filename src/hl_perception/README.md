# hl_perception

`object_pose_source.py` publishes the box on `/hl/objects` in the `map` frame, from simulator ground truth or from ArUco markers with depth.

**Status:** both sources implemented and used by the P1 and P2 missions. **Later:** a learned source (WP2.7, optional).

## The fiducial source measures the box while the robot moves

1. It pairs a colour image with the depth image of the same time stamp.
2. It finds the ArUco markers (DICT_4X4_50) on the top and the four sides of the box.
3. It takes the marker position from the depth image and the camera intrinsics.
4. It computes the box pose from each marker and averages the markers that agree, weighted by their size in the image.
5. It transforms the result with the camera pose at the time of the image.

`hl_perception/markers.py` holds this geometry, free of ROS. In simulation the source compares every detection with the ground truth and publishes the error on `/hl/perception/pose_error`.

The source also publishes the time stamp of every processed image on `/hl/perception/alive`. The safety supervisor uses it as a heartbeat, because an empty view is normal and a silent detector is not. The parameter `enabled` silences the source for fault tests.

## Tests

`test/test_markers.py` renders the marked box for twelve viewpoints along the mission and recovers its pose.

See [architecture.md §5.3](../../docs/architecture.md#53-perception-sources) and the [roadmap](../../docs/roadmap.md).
