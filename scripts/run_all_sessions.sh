#!/bin/bash
# Records the three evaluation runs, one Gazebo boot each, then you can run
# scripts/analyze_sessions.py on the result.
#
#   perception     YOLO + LiDAR raw topics, no decision engine (constant speed)
#   track1_oracle  CaT-DISeR fed by ground-truth "oracle" vision evidence
#   track2_yolo    CaT-DISeR fed by real YOLO detections
#
# Track 1 vs Track 2 separates "is the decision logic right?" from
# "is the vision model good enough?".
set -eo pipefail

WS="${PIPELINE_WS:-$HOME/pipeline_ws}"
COMMON="cruise_speed:=0.08 world:=pipeline_defect.sdf"
DECISION_TOPICS=(/odom /lidar_evidence /vision_evidence /tcri/segment_bundle /tcri/segment_report /nav/speed_override /ground_truth/defects)

run() {
    echo ""
    echo "================================================================"
    echo "RUNNING: $1"
    echo "================================================================"
    bash "$WS/scripts/run_session.sh" "$@"
}

run perception \
    "ros2 launch pipeline_yolo yolo_pipeline.launch.py $COMMON use_oracle:=false engine:=none" \
    "$WS/ARTIFACTS/perception_bag" \
    /camera/image_raw /yolo/detections /scan /lidar_geometry /odom /ground_truth/defects
sleep 5

run track1_oracle \
    "ros2 launch pipeline_tcri tcri_pipeline.launch.py $COMMON use_oracle:=true engine:=catdiser" \
    "$WS/ARTIFACTS/track1_oracle_bag" \
    "${DECISION_TOPICS[@]}"
sleep 5

run track2_yolo \
    "ros2 launch pipeline_yolo yolo_pipeline.launch.py $COMMON use_oracle:=false engine:=catdiser" \
    "$WS/ARTIFACTS/track2_yolo_bag" \
    "${DECISION_TOPICS[@]}"

echo ""
echo "All sessions recorded in $WS/ARTIFACTS"
echo "Next: python3 $WS/scripts/analyze_sessions.py"
