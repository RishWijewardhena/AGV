# Docking AprilTag

[`tag36h11_id0_80mm.pdf`](tag36h11_id0_80mm.pdf) is the marker for the docking station: AprilTag
family **tag36h11, ID 0**, with an **80 mm** black square and a one-cell (10 mm) white border, so
the sticker is **100 × 100 mm**. The pattern is the official
[`tag36_11_00000.png`](https://github.com/AprilRobotics/apriltag-imgs/tree/master/tag36h11).

The robot's USB camera (XYKJ-8M, `/dev/video0`, planned at 1280×720) is meant to find it with
`apriltag_ros`: family `36h11`, size `0.080` (the black square in metres). That ROS setup and the
camera calibration are not done yet.

## Printing and mounting

1. Print at **"Actual size" / 100 %**, not "Fit to page".
2. Measure the black square: it must be 80.0 mm. A wrong size gives `apriltag_ros` a wrong
   distance.
3. Use matte paper and glue it flat on a rigid board.
4. Cut between the corner marks and keep the whole white border. The station's platform is black,
   so the border is the only thing that separates the tag's black edge from the background.
5. Mount it upright, square to the direction the AGV docks from, at about the camera's height.

Give each further station the next ID (1, 2, ...) from the same family.

## Checked

The AprilRobotics detector (the one `apriltag_ros` uses) reads the PDF as ID 0 with no bit
errors, including the cut-out sticker on a black background and down to 28 px across.
OpenCV's ArUco detector misses this tag on a black background, so don't use it to check it.
