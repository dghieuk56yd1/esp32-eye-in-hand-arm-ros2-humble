#!/bin/bash
# One-time: YOLO (ultralytics) + ByteTrack deps for the system Python used by ROS 2 Humble.
# numpy<2 keeps cv_bridge working. Large download (PyTorch), run it early.
set -e
python3 -m pip install --user --upgrade pip
python3 -m pip install --user "numpy<2" "ultralytics>=8.1" "lap>=0.5.12"
python3 -c "import ultralytics, numpy; print('ultralytics', ultralytics.__version__, 'numpy', numpy.__version__)"
