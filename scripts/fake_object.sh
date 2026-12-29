#!/bin/bash
# Vật GIẢ thay cho camera.sh + vision.sh: tay chạy như có vật, không cần vật thật.
#   ./scripts/fake_object.sh              vật giả đổi chỗ sau mỗi lần gắp
#   ./scripts/fake_object.sh 0.26 0.03    một chỗ cố định: 26 cm phía trước đế, 3 cm bên trái (số âm = bên phải)
#   ./scripts/fake_object.sh ngang        vật chạy sang trái, phải: thử đế          (doc: ra, vào = vai, khuỷu, cổ tay;
#                                         tron: tất cả). Cửa sổ kia chạy: ALIGN_ONLY=1 ./scripts/ibvs.sh
source "$(dirname "$0")/_env.sh"
# the same locks as camera.sh and vision.sh: real and fake objects must not come at the same time
exec 8>/tmp/arm_camera.lock 9>/tmp/arm_vision.lock
flock -n 8 && flock -n 9 || { echo "!! camera.sh hoặc vision.sh đang chạy: bấm Ctrl+C ở hai cửa sổ đó trước"; exit 1; }
exec python3 "$REPO/tools/fake_object.py" "$@"
