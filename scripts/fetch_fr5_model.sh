#!/bin/bash
# Download Fairino's FR5 robot model (URDF + meshes) for the RViz view
# (viz/view.launch.py). The model is Fairino's (github.com/FAIR-INNOVATION/
# frcobot_ros2, fairino_description); it is fetched, not copied into this repo.
#
#   scripts/fetch_fr5_model.sh [target dir]   # default ~/.cache/dreamkeeper/fairino_description
set -euo pipefail
REPO=https://raw.githubusercontent.com/FAIR-INNOVATION/frcobot_ros2
REV=eea6fb85abd4f3d6beb5913eaab37bf2161a220b      # the revision the view was checked with
DEST=${1:-$HOME/.cache/dreamkeeper/fairino_description}

mkdir -p "$DEST/urdf" "$DEST/meshes/fairino5_v6"
curl -sfL -o "$DEST/urdf/fairino5_v6.urdf" "$REPO/$REV/fairino_description/urdf/fairino5_v6.urdf"
for link in base_link shoulder_link upperarm_link forearm_link wrist1_link wrist2_link wrist3_link; do
    curl -sfL -o "$DEST/meshes/fairino5_v6/$link.STL" \
        "$REPO/$REV/fairino_description/meshes/fairino5_v6/$link.STL"
done
echo "FR5 model in $DEST:"
ls -la "$DEST/urdf" "$DEST/meshes/fairino5_v6"
