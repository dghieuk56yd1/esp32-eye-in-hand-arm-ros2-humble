#!/bin/bash
# One-time: YOLO (ultralytics) + ByteTrack deps for the system Python used by ROS 2 Humble.
# numpy<2 keeps cv_bridge working. Large download (PyTorch), run it early.
set -e
python3 -m pip install --user --upgrade pip
python3 -m pip install --user "numpy<2" "ultralytics>=8.1" "lap>=0.5.12"
# ultralytics pulls a new setuptools; colcon/ament_python on Humble need setuptools < 80
python3 -m pip install --user "setuptools<70"
python3 -c "import ultralytics, numpy, setuptools, torch; print('ultralytics', ultralytics.__version__, 'numpy', numpy.__version__, 'setuptools', setuptools.__version__, 'cuda', torch.cuda.is_available())"
