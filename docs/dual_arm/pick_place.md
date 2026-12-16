# Demo gắp-thả hộp và giao diện ROS 2

Các lệnh trong tài liệu này chạy từ thư mục gốc workspace. Đây là các demo
gắp-thả hộp dùng để đối chiếu. Trạm lắp bu-lông với SMC dùng
[`assemble.sh`](../../scripts/dual_arm/assemble.sh); xem [hướng dẫn assembly](assembly.md).

## Điều khiển song song và ghi toàn bộ tín hiệu

```bash
./scripts/build.sh
./scripts/dual_arm/pick_place_parallel.sh
```

Đóng simulator cũ trước khi chạy. Hai tay xử lý đồng thời từng cặp: **(L1,R1) → (L2,R2) → (L3,R3)**. Mỗi cặp cùng mở gripper, tiếp cận, hạ xuống, gắp, nâng, chuyển qua hai làn bên trái/phải, đặt, thả và về tư thế chờ. Các pha có barrier đồng bộ; chuyển động của hai tay trong mỗi pha chạy đồng thời.

cuRobo dùng **một model 12 DOF với hai TCP**, không khóa tay nào. Tự va chạm bao gồm va chạm chéo hai tay và cả hai payload. Quỹ đạo được kiểm tra thêm trong MuJoCo với **cả hai tay và hai vật di chuyển tại cùng thời điểm**. C++ nhận một action `/dual_arm_controller/follow_joint_trajectory` gồm 12 khớp, dùng chung một thời điểm bắt đầu và một trục thời gian. Hai gripper nhận lệnh đồng thời qua action riêng của từng bên.

Các biểu đồ tổng hợp cũ đã được xóa. Đồ thị hiện tại chỉ thể hiện **tín hiệu theo thời gian xuyên suốt pick-and-place**.

Mỗi lần chạy tạo thư mục riêng trong `reports/parallel_signals/`; `reports/parallel_signals/latest` trỏ đến lần chạy mới nhất. Script in đường dẫn đầy đủ khi bắt đầu. Các lần chạy không ghi đè dữ liệu của nhau.

| File trong thư mục lần chạy | Nội dung |
| --- | --- |
| `control_signals.csv` | **500 Hz**: góc đặt/thực tế, vận tốc, gia tốc, torque PD/FF/tổng của 12 khớp; lệnh và trạng thái gripper; TCP; pose cả 6 hộp; phase và trạng thái action |
| `raw_state.csv` | Cùng mốc thời gian: toàn bộ `qpos`, `qvel`, `qacc`, `ctrl`, `actuator_force`, `qfrc_actuator`, `qfrc_applied` của model, bao gồm cả cơ cấu gripper và free joint của hộp |
| `recording.json` | Số hàng, bước thời gian, thời điểm đầu/cuối, tên actuator, tên/type joint và địa chỉ qpos/qvel để đọc lại mảng raw |
| `plans/*.npz` | Tất cả waypoint 12 khớp, thời gian và tên khớp của từng quỹ đạo cuRobo |
| `report.json` | Phiên bản GPU/phần mềm, mục tiêu, kiểm tra quỹ đạo, kết quả gắp/đặt thực tế và trạng thái tác vụ |
| `phase_intervals.json` | Khoảng thời gian mô phỏng của từng phase trong bản ghi |
| `signal_summary.json` | Số mẫu, tần số, kiểm tra không thiếu mẫu và thời gian quan sát thấy hai tay thực sự cùng chuyển động |
| `left_control_signals.png/pdf` | 6 khớp tay trái: góc đặt/thực tế và torque điều khiển theo thời gian |
| `right_control_signals.png/pdf` | Tín hiệu tương ứng của tay phải |
| `tracking_and_velocity.png/pdf` | Sai số bám góc và vận tốc thực của hai tay trên cùng trục thời gian |
| `gripper_and_parallel_motion.png/pdf` | Lệnh gripper, góc driver, chuẩn vận tốc và trạng thái hai tay hoạt động đồng thời |

**Ghi dữ liệu trực tiếp trong vòng vật lý C++ mỗi 2 ms**, không phụ thuộc callback ROS hay lúc Python đang lập kế hoạch. Dữ liệu bao gồm cả khởi tạo, chờ planner, giữ tư thế, đóng/mở gripper và các đoạn chuyển động. Trước khi ghi, MuJoCo cập nhật lực/động học tại trạng thái hiện tại để đồng nhất timestamp, q, ctrl và torque. Dịch vụ `/stop_recording` chỉ đóng file sau khi mọi action kết thúc; plots chỉ đọc lại file đã flush/đóng. Cửa sổ có thể giữ mở sau tác vụ nhưng không tiếp tục ghi vô hạn. Reset bằng `R` bị khóa khi có recorder để không làm quay ngược thời gian.

Trong chế độ PD, `ctrl` của 12 actuator tay máy là **góc đặt (rad)**.
Trong chế độ SMC của assembly, `ctrl` là **mô-men Nm**; `q_ref_rad` được lưu riêng,
có thêm mặt trượt và các thành phần mô-men SMC. Trong chế độ PD của demo hộp, torque tổng (N·m) là torque actuator PD cộng bù trọng lực/Coriolis trong `qfrc_applied`; đây không phải cảm biến lực hay điện năng. Gripper `ctrl` dùng thang **0–255** của model Robotiq, góc driver dùng rad, aperture chỉ là ước lượng. `time_s` là simulation time; `wall_time_s` được giữ riêng. Phần tô xám trên đồ thị gồm thời gian khởi tạo/lập kế hoạch/kiểm tra. Dữ liệu lưu và dữ liệu vẽ đều dùng toàn bộ mẫu gốc.

Bộ đọc kiểm tra số hàng hai CSV trùng manifest và mọi khoảng thời gian liên tiếp bằng 0,002 s. Trạng thái `recording.json: complete` có nghĩa file đã đóng đầy đủ; tác vụ vật lý chỉ thành công khi `report.json: success` là `true`. Báo cáo cũng yêu cầu quan sát được chuyển động thực đồng thời của hai tay, không chỉ hai cờ action cùng bật.

```bash
# Chạy không giao diện, kết thúc sau khi lưu data và plots:
./scripts/dual_arm/pick_place_parallel.sh headless:=true exit_when_done:=true

# Chỉ thử cặp đầu:
./scripts/dual_arm/pick_place_parallel.sh pair_limit:=1

# Vẽ lại từ dữ liệu đã lưu, không cần chạy simulator hoặc GPU:
.venv/bin/python src/dual_arm_mujoco/planner/plot_control_signals.py reports/parallel_signals/latest
```

Lần đầu bài toán 12 DOF có thể phải biên dịch kernel CUDA/Warp. Bản ghi vẫn tiếp tục trong lúc chờ, vì vậy các đoạn đầu giữ nguyên tín hiệu là dữ liệu thật. CSV đầy đủ có thể lớn vài trăm MB; các file được lưu nguyên vẹn theo yêu cầu, không rút mẫu.

## Xem scene và thao tác camera

Từ thư mục workspace:

```bash
./scripts/build.sh
./scripts/dual_arm/preview.sh
```

Cửa sổ preview mở ở trạng thái **PAUSED**. Sàn caro xanh dương trải vô hạn, camera mặc định nhìn chếch xuống 35°; mặt bàn xanh xám. Bàn có kích thước 2,8 × 1,6 m, mặt bàn cao 0,8 m; đế robot đặt tại x = ±0,7 m, y = 0,2 m, cách nhau **1,4 m**. So với bố trí 1,6 m trước đó, mỗi đế dịch vào giữa 10 cm.

Có **6 hộp cạnh 6 cm**, khối lượng 80 g/hộp, xếp hàng phía sau tại `y=+0.6 m`; 6 ô đặt phía trước tại `y=-0.5 m`. Trong world frame, **+Y là sau, -Y là trước**. Mỗi tay xử lý 3 hộp cùng màu. Tư thế chờ gập gọn (`q=[0, -2.0, 2.6, -2.17079632679, -pi/2, 0]`) mở hành lang chuyển vật ở giữa hai tay; khoảng cách đế gần hơn không yêu cầu gripper phải chụm vào nhau khi đang chờ.

Node báo khoảng hở nhỏ nhất giữa collision geometry của hai tay, kể cả gripper, tại tư thế khởi tạo và khi kết thúc. Khoảng hở dương chỉ xác nhận hai tay tách nhau ở tư thế đang kiểm tra. Khi phát triển điều khiển song song, cần kiểm tra va chạm trên toàn quỹ đạo; khoảng cách hai đế không tự bảo đảm tránh va chạm.

Ánh sáng dùng hai đèn directional và ambient để chiếu đều toàn bộ sàn, kể cả vùng xa; đèn chính tạo bóng còn đèn phụ làm sáng vùng tối.

| Thao tác | Chức năng |
| --- | --- |
| `Space` | Chạy / tạm dừng mô phỏng |
| `R` | Khôi phục tư thế và vật thể ban đầu |
| Kéo chuột trái | Xoay camera |
| Kéo chuột phải | Di chuyển camera |
| `Shift` + kéo chuột | Đổi trục thao tác camera |
| Cuộn chuột | Phóng to / thu nhỏ |
| `Esc` hoặc đóng cửa sổ | Thoát |

Trong preview, bấm `Space` chỉ cho actuator vị trí giữ tư thế ban đầu. Để thực hiện pick-and-place tự động, dùng lệnh dưới đây.

## Pick-and-place tuần tự bằng cuRobo

Từ workspace, cài planner một lần rồi build và chạy:

```bash
./scripts/setup_curobo.sh
./scripts/build.sh
./scripts/dual_arm/pick_place.sh
```

Trên máy đã được cài và build, chỉ cần `./scripts/dual_arm/pick_place.sh`. Đóng cửa sổ preview cũ trước khi chạy để tránh hai simulator publish cùng topic. Demo tự chạy, không cần bấm `Space`. Khi hoàn tất, cửa sổ giữ nguyên kết quả; đóng cửa sổ hoặc `Ctrl+C` để thoát. Chạy lại script để khởi tạo lại 6 hộp.

Thứ tự được khai báo trong [pick_place_tasks.json](../../src/dual_arm_mujoco/models/pick_place_tasks.json): **L1 → R1 → L2 → R2 → L3 → R3**. Mỗi tay hoàn tất gắp, đặt và về tư thế chờ trước khi tay kia được giao hộp tiếp theo.

| Lượt | Tay | Hộp | Vị trí gắp XY (m) | Vị trí đặt XY (m) |
| --- | --- | --- | --- | --- |
| L1 | Trái | `red_cube` | (-0.1, +0.6) | (-0.1, -0.5) |
| R1 | Phải | `blue_cube` | (+0.1, +0.6) | (+0.1, -0.5) |
| L2 | Trái | `red_cube_2` | (-0.3, +0.6) | (-0.3, -0.5) |
| R2 | Phải | `blue_cube_2` | (+0.3, +0.6) | (+0.3, -0.5) |
| L3 | Trái | `red_cube_3` | (-0.5, +0.6) | (-0.5, -0.5) |
| R3 | Phải | `blue_cube_3` | (+0.5, +0.6) | (+0.5, -0.5) |

Vị trí đặt Z được suy ra từ site đánh dấu trong MJCF, không chép tọa độ vào planner. Topic pose được tạo tự động cho các body có free joint, bao gồm cả 6 hộp.

Mỗi tay thực hiện: mở gripper → pregrasp cao hơn vật 18 cm → hạ xuống → đóng gripper → nâng 20 cm → chuyển đến trên ô đặt → hạ xuống → mở gripper → rút lên → home. Vật được giữ bằng **tiếp xúc và ma sát**, không dùng weld, thay đổi qpos hay dịch chuyển vật trong simulator để giả lập gắp.

Lần đầu có thể chờ biên dịch kernel CUDA/Warp; các lần sau dùng cache. Log console ghi rõ tay và pha đang lập kế hoạch/thực thi.

```bash
# Kiểm tra tự động cả hai tay, không mở GUI, tự thoát khi hoàn tất:
./scripts/dual_arm/pick_place.sh headless:=true exit_when_done:=true

# Chạy riêng một tay để debug:
./scripts/dual_arm/pick_place.sh arm:=left
./scripts/dual_arm/pick_place.sh arm:=right

# Chỉ chạy hai lượt L1, R1 để kiểm tra nhanh:
./scripts/dual_arm/pick_place.sh task_limit:=2
```

Kết quả ghi vào `reports/rear_to_front/report.json`: phiên bản cuRobo/PyTorch, GPU, sai số FK, thời gian từng pha, số mẫu kiểm tra va chạm, độ cao nâng, vị trí đặt cuối và trạng thái `success`. Cuối chu trình, tất cả hộp đã đặt được kiểm tra lại để phát hiện xê dịch do các lượt sau. Khi lỗi, demo dừng và xuất dữ liệu/biểu đồ của phần đã quan sát; không đánh dấu các hộp chưa chạy là thành công.

### Dữ liệu tuần tự cũ

Chế độ tuần tự giữ lại CSV/JSON để đối chiếu; các biểu đồ tổng hợp đã được gỡ và không tự tạo lại. Đồ thị tín hiệu toàn thời gian nằm trong lần chạy song song ở mục trên.

### Planner và bộ điều khiển

- [scene_model.py](../../src/dual_arm_mujoco/planner/scene_model.py) đọc model MuJoCo đã compile, sinh URDF cho cả hai tay với đúng transform và TCP của gripper, tạo collision spheres từ capsule/cylinder/mesh. Trước khi chạy, node so sánh FK của cuRobo với MuJoCo; sai quá 0,1 mm hoặc quaternion không khớp sẽ dừng.
- Planner dùng vùng làm việc khuỷu hướng lên/cổ tay hướng xuống để tránh các nghiệm IK tương đương quay dư 2π. Các giới hạn kế hoạch (rad) là pan ±π, lift [-π, 0], elbow [0.05, 3.0], wrist 1 [-3.8, 0.5], wrist 2 [-2.8, -0.35], wrist 3 ±π; model MuJoCo giữ nguyên giới hạn cơ khí upstream.
- [sequential_pick_place.py](../../src/dual_arm_mujoco/planner/sequential_pick_place.py) dùng **cuRoboV2 v0.8.0**, IK, trajectory optimization và graph fallback. Mỗi lượt chỉ tối ưu 6 khớp của tay đang làm việc; 6 khớp tay còn lại bị khóa ở trạng thái đo được và geometry của nó vẫn tham gia kiểm tra va chạm. Quỹ đạo cuRobo trả về gồm cả khớp khóa, nên node chọn lại cột theo tên khớp trước khi gửi.
- Planner cập nhật bàn, đế và các vật trong collision world. Trong pha chuyển vật ở trên cao, một sphere bao vật được gắn vào model **lập kế hoạch**; đây không phải liên kết vật lý trong MuJoCo. Các pha tiếp cận/đặt dùng kiểm tra độc lập với hình học cube thực tế.
- Mỗi đường đi được kiểm tra thêm bằng `mj_forward`/collision geometry trong một bản sao scene, nội suy không quá 0,01 rad/khớp/mẫu, gồm vật đang cầm. Chỉ tiếp xúc có chủ đích giữa gripper của đúng tay và vật đang gắp được chấp nhận. Chạy kiểm tra này không tác động trạng thái simulator.
- [simulation_control.hpp](../../src/dual_arm_mujoco/src/simulation_control.hpp) triển khai ROS action servers trong C++, nội suy quỹ đạo ở bước vật lý 2 ms, dùng actuator PD có sẵn và feedforward trọng lực/Coriolis cho 12 khớp tay máy. Gripper tiếp tục dùng mô hình cơ cấu và lực giới hạn upstream.
- Trong chế độ tuần tự, một khóa chung chỉ cho phép **một action tay hoặc gripper** chạy tại một thời điểm. Chế độ song song dùng reservation riêng từng tay; action 12 khớp giữ cả hai reservation và chạy đồng bộ. Lệnh sai tên khớp, ngoài giới hạn, thời gian không tăng, tốc độ đoạn quá 2 rad/s hoặc điểm đầu lệch trạng thái hiện tại quá 0,1 rad bị từ chối. Demo giới hạn tốc độ quỹ đạo ở 0,55 rad/s.
- Bộ giám sát runtime dừng mô phỏng khi có xuyên giữa hai tay hoặc robot/bàn quá 3 mm. Đây là bảo vệ cho demo mô phỏng; chưa phải bộ điều khiển robot thật hay chứng nhận an toàn liên tục cho mọi chuyển động.

Sau khi nâng, vật phải tăng độ cao ít nhất 10 cm; sau khi đặt, tâm vật phải nằm trong 2,5 cm theo XY và gần mặt bàn. Demo chỉ báo thành công khi tất cả lượt đã chọn được xác nhận bằng pose thực đo từ simulator.

## Cấu trúc

```text
src/dual_arm_mujoco/
  CMakeLists.txt
  package.xml
  src/compose_model.cpp      # Ghép UR10e + gripper khi build bằng C++
  src/mujoco_viewer.cpp      # ROS 2 node, simulation loop, OpenGL viewer
  src/simulation_control.hpp # C++ sequential/parallel actions and monitoring
  src/signal_recorder.hpp    # Native 500 Hz complete recording
  planner/scene_model.py     # MJCF -> cuRobo model and independent path checks
  planner/sequential_pick_place.py # cuRobo planner + sequential task coordinator
  planner/evaluation.py      # CSV metrics for the legacy sequential mode
  planner/parallel_pick_place.py # Coupled 12-DOF cuRobo coordinator
  planner/plot_control_signals.py # Saved full-duration time-series plots
  models/scene.xml           # Bàn, hai robot, vật thể, camera, ánh sáng
  models/pick_place_tasks.json # Thứ tự 6 hộp và site đích
  models/vendor/            # Model gốc, mesh, license từ Menagerie
  launch/preview.launch.xml # ROS launch bằng XML
  launch/sequential.launch.py # Sequential demo
  launch/parallel.launch.py   # Parallel demo + native signal recorder
scripts/
  setup_deps.sh
  build.sh
  preview.sh
  setup_curobo.sh
  pick_place.sh
  pick_place_parallel.sh
```

Simulator và bộ điều khiển viết bằng C++; planner cuRobo dùng node Python riêng. Preview launch dùng XML, demo tuần tự dùng Python launch. Build sinh model `ur10e_with_gripper.xml` từ XML gốc rồi dùng MJCF attachment để nhân thành hai robot, tự tách tên bằng prefix `left_` và `right_`. Pose khởi tạo được đặt theo tên khớp trong [node C++](../../src/dual_arm_mujoco/src/mujoco_viewer.cpp). Mặt bích dùng đúng pose `attachment_site` của model UR10e.

## ROS 2 và kiểm tra

Node publish trạng thái; các topic pose và action servers được bật khi `control_enabled:=true`:

| Topic | Kiểu | Nội dung |
| --- | --- | --- |
| `/joint_states` | `sensor_msgs/msg/JointState` | 12 khớp tay máy và 16 khớp cơ cấu hai gripper, tên riêng cho từng bên |
| `/clock` | `rosgraph_msgs/msg/Clock` | Thời gian mô phỏng, dừng khi pause |
| `/<tên_hộp>/pose` | `geometry_msgs/msg/PoseStamped` | Pose đo từ simulator cho cả 6 hộp, frame `world` |
| `/simulation_status` | `std_msgs/msg/String` | `ready`, `executing:left/right`, hoặc `fault: ...` |

| Action | Kiểu |
| --- | --- |
| `/left_arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` |
| `/right_arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` |
| `/dual_arm_controller/follow_joint_trajectory` (parallel mode) | `control_msgs/action/FollowJointTrajectory`, 12 khớp |
| `/left_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` |
| `/right_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` |

Gripper `command.position` là độ mở 0–0,085 m; dùng `max_effort=0` để giữ giới hạn lực upstream. Các giá trị `max_effort` khác bị từ chối. Kết quả độ mở là ước lượng từ góc driver joint; thành công gắp được xác nhận bằng chuyển động thực của vật. FollowJointTrajectory dùng header timestamp bằng 0 và thời gian tương đối; hỗ trợ hủy goal để giữ tư thế khớp hiện tại. Chế độ PD dùng vị trí và thời gian waypoint. Chế độ SMC tạo tham chiếu C2
quintic từ waypoint để tính q/dq/ddq tham chiếu cho luật điều khiển.

URDF được sinh cho planner trong thư mục report `generated_robot/`; chưa publish TF hoặc dùng `robot_state_publisher`. Viewer dùng trực tiếp MJCF. Node ROS chạy theo wall time và publish timestamp theo simulation time. Consumer cần thời gian mô phỏng nên bật `use_sim_time`.

Kiểm tra vật lý không mở cửa sổ (5.000 bước × 2 ms = 10 giây mô phỏng):

```bash
./scripts/dual_arm/preview.sh headless:=true steps:=5000
```

Chế độ này chạy vật lý trên CPU, không tạo OpenGL context; `paused` không áp dụng. Chương trình báo lỗi nếu trạng thái không hữu hạn, MuJoCo tự reset do mất ổn định, hoặc scene ở đầu/cuối lần chạy có xuyên vật thể quá 1 mm hay hai tay chạm/xuyên nhau. Đây là kiểm tra scene và pose hiện tại, chưa chứng nhận quỹ đạo an toàn cho chuyển động tương lai.

Lưu ảnh bằng render thực tế rồi tự đóng cửa sổ:

```bash
./scripts/dual_arm/preview.sh quit_after_seconds:=3.0 snapshot_path:="$PWD/scene_preview.png"
```

Xem ROS từ terminal khác:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /joint_states --once
ros2 topic echo /clock --once
```

Kiểm tra hồi quy sau khi cài planner và build:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
.venv/bin/python -m unittest discover -s tests -v
RUN_ROS_INTEGRATION=1 ROS_DOMAIN_ID=58 .venv/bin/python -m unittest discover -s tests -p test_action_bridge.py -v
RUN_ROS_INTEGRATION=1 ROS_DOMAIN_ID=61 .venv/bin/python -m unittest discover -s tests -p test_parallel_bridge.py -v
```

Test geometry xác nhận model 12 khớp, khóa tay nghỉ, không bỏ kiểm tra chéo hai tay, bắt geometry xuyên nhau, xấp xỉ capsule đúng, vùng joint kế hoạch và bố trí 6 hộp từ sau ra trước. Test trajectory xác nhận 6 khớp khóa không bị đọc thành waypoint bổ sung. Test action khởi chạy C++ simulator riêng để kiểm tra từ chối goal lỗi, khóa tay còn lại, hủy/giải phóng khóa và feedback đo thực. Test evaluation kiểm tra đổi đơn vị sai số, RMSE, phân rã thời gian, tích phân cơ học bỏ qua khoảng chờ và không gán thành công cho hộp chưa chạy.

Chế độ song song dùng phối hợp 12 khớp và barrier giữa các pha. Chế độ tuần tự cũ vẫn là lựa chọn riêng để kiểm tra đối chiếu.
