
Method: C - Quality-Aware Dual-Camera Fusion
Configuration: YOLO 416
Trials: 3
Duration per trial: 15.0s
Cooldown: 5.0s

Perception configuration:
YOLO imgsz=416, conf=0.05, iou=0.45
classes=[0], device=CPU
Dual-camera batch inference, batch_wait=0.06s
Per-camera minimum inference interval=0.24s

RGB-D synchronization:
queue_size=30, slop=0.10s

Fusion configuration:
method=C
sync_slop=0.10s
voxel_size=0.03m
quality_reference_coverage=0.02
quality_time_constant=0.10s

Current quality score:
Q=(Confidence * CoverageScore * DepthRatio * Freshness)^0.25
CoverageScore=Coverage/(Coverage+0.02)
Freshness=exp(-Age/0.10)

Global depth MAD is recorded as a diagnostic metric.
It is not directly included in the current Q calculation.

Recorded:
- Fixed and Wrist RGB, YOLO, masks and detections
- Fixed and Wrist world point clouds
- C fused world point cloud
- Runtime rate and age P50/P95/MAX
- Raw quality messages and valid-frame statistics
- Q_fixed, Q_wrist and fusion weights
- Fusion input/output point counts
- Synchronization skew and processing time
- Per-trial fusion logs

No robot or camera configuration is modified.
No A/B result is overwritten.
No video recording is performed.
