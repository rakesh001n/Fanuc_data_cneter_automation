# YOLO Vision Architecture

## Goal

Replace the color-fiducial detector with a conventional YOLO plus RGB-D pipeline. The detector identifies server components in the image; it does not command the robot.

## Initial Classes

Use these class names in the dataset and model configuration:

```text
hdd
hdd_btn
status_power
status_health
status_fault
```

Add more status-light classes only when the first label review shows that color or location alone is insufficient.

## ROS 2 Nodes

```text
bay_rgbd
  /bay/image_raw
  /bay/depth/image_raw
  /bay/camera_info
        |
        v
bay_yolo_detector
  /detections          vision_msgs/Detection2DArray
        |
        v
target_pose_estimator
  /targets/hdd
  /targets/button
  /targets/status_lights
        |
        v
service_hdd
  /hdd_task/state
  /hdd_task/cancel
```

The existing `vision` node is the temporary color/depth implementation. The replacement should preserve the target pose topics where possible so the task manager remains the motion-facing interface.

## Detection Rules

1. Reject detections below the configured confidence threshold.
2. Clamp the bounding box to the image dimensions.
3. Use the median valid depth from the inner 50 percent of the box, not a single pixel.
4. Reject a box with too few valid depth pixels or an implausible distance.
5. Transform the camera-frame point into `base_link` using the image timestamp.
6. Reject stale poses and transforms.
7. Publish class, confidence, timestamp and pose for debugging.

## Status-Light Handling

Status lights are verification targets, not manipulation targets. The task manager should use them to confirm server power, bay health or completion state. A status-light detection must not trigger arm motion by itself.

## Implementation Order

1. Create a dataset folder and class map.
2. Record or export RGB frames from Gazebo.
3. Label `hdd` and `hdd_btn` first.
4. Train a small model and validate it on held-out slots.
5. Implement `bay_yolo_detector` with confidence parameters.
6. Add depth fusion and TF2 pose output.
7. Add status-light detections and verification logic.
8. Replace the color detector in `hdd_demo.launch.py`.
9. Run the state-machine validation sequence.

## Safety Boundary

YOLO output is untrusted perception input. MoveIt, target freshness checks, joint limits, task-state checks and the bay feedback state machine remain mandatory. A high-confidence detection must never bypass the controller or safety checks.
