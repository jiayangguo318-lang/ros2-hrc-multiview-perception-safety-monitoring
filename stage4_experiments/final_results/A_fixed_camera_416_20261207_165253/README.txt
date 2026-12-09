
METHOD A - FIXED CAMERA ONLY
Configuration: YOLO11n-seg, 416, conf=0.05, CPU
Classes: [0]
Max inference rate: 6 Hz
RGB-D synchronization: queue=30, slop=0.10s

Trials: 3
Duration per trial: 15.0s
Cooldown: 5.0s

Metrics:
Message count, frequency, age P50/P95/MAX,
maximum message arrival gap.

YOLO_RGB topic: /yolo/person_rgb

Note:
B collector used /yolo/person_segmentation,
which had no publisher in the recorded B experiment.
YOLO_RGB rates should therefore not be treated
as a directly matched A/B metric.
