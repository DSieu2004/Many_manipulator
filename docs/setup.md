# Cài đặt môi trường và GPU

Các lệnh dưới đây chạy từ thư mục gốc workspace. Máy cần Ubuntu 22.04,
ROS 2 Humble và GPU NVIDIA hỗ trợ CUDA cho cuRobo.

## Cài lại dependency

Máy hiện tại đã có ROS 2 Humble và thư viện cần thiết. Trên một máy Ubuntu 22.04 mới đã cài ROS 2 Humble:

```bash
sudo apt install build-essential cmake curl pkg-config python3-venv python3-pyqt5 python3-colcon-common-extensions \
  libglfw3-dev libgl1-mesa-dev libpng-dev libtinyxml2-dev mesa-utils \
  ros-humble-rclcpp ros-humble-ament-index-cpp ros-humble-sensor-msgs \
  ros-humble-rosgraph-msgs ros-humble-launch-ros ros-humble-launch-xml \
  ros-humble-rclcpp-action ros-humble-control-msgs ros-humble-geometry-msgs \
  ros-humble-trajectory-msgs ros-humble-std-msgs ros-humble-std-srvs ros-humble-rclpy
./scripts/setup_deps.sh
./scripts/setup_curobo.sh
./scripts/build.sh
./scripts/dual_arm/assemble.sh
```

MuJoCo SDK **3.17.0** được tải về [.deps/](../.deps/), không cài đè thư viện hệ thống. Script dành cho Linux x86_64, xác minh SHA-256 do upstream công bố. CMake dùng SDK này mặc định; có thể truyền `-DMUJOCO_ROOT=/đường/dẫn/sdk` cho CMake nếu cần. Bản install hiện tại tham chiếu thư viện SDK trong workspace; khi chuyển hoặc xóa SDK, hãy build lại.

Model được tải từ [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), cố định commit `f3b6013629c7b94f8ee93fd977b161fa8350f9bc`. [Danh sách file](../scripts/model_files.txt) và [checksum](../scripts/model_sha256.txt) cho phép tải lại đúng mesh/XML. Các file gốc và giấy phép nằm trong [vendor/](../src/dual_arm_mujoco/models/vendor/), không sửa trực tiếp. SDK và model tải về được bỏ qua trong Git; chạy script setup sau khi clone.

## Môi trường cuRobo

Planner dùng [.venv/](../.venv/) Python 3.10 với `--system-site-packages` để sử dụng ROS 2 Humble; không thay Python/ROS hệ thống. Các phiên bản chính: cuRobo 0.8.0, PyTorch 2.5.1 + CUDA 12.4, NumPy 1.26.4, MuJoCo Python 3.17.0, Warp 1.18.0, cuda-core 0.7.0. NVIDIA driver trên máy hỗ trợ các runtime này; không cần cài CUDA Toolkit toàn hệ thống.

cuRobo được cài editable từ [.deps/curobo-0.8.0/](../.deps/curobo-0.8.0/) để giữ YAML task configs mà wheel upstream không đóng gói. Source upstream không sửa trực tiếp. API của v0.8.0 khác v0.7.x; không thay phiên bản cuRobo mà bỏ qua kiểm tra lại.

## GPU RTX 4050

**MuJoCo native C/C++ tính vật lý trên CPU, render OpenGL trên GPU; cuRobo tính toán lập kế hoạch trên GPU.** Cài CUDA không chuyển `mj_step()` sang GPU. Project chưa tích hợp MJX/MuJoCo Warp cho mô phỏng vật lý trên GPU.

[Script chạy](../scripts/dual_arm/preview.sh) và [launch file](../src/dual_arm_mujoco/launch/preview.launch.xml) thiết lập NVIDIA PRIME:

```bash
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
```

Node ghi `OpenGL vendor` và `renderer` khi khởi động. Mặc định `require_nvidia:=true` sẽ báo lỗi nếu OpenGL không dùng NVIDIA. Kiểm tra:

```bash
__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia glxinfo -B
nvidia-smi
```

Nếu chủ động muốn render trên GPU khác:

```bash
./scripts/dual_arm/preview.sh require_nvidia:=false
```

