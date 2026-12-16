# Project B — Trạm phân loại trên băng tải 4 tay UR10e

## Bố trí

| Tay | Vị trí đế (x, y) | Phía |
| --- | --- | --- |
| A | (−0,70, +0,62) m | sau, gần đầu vào |
| B | (+0,70, +0,62) m | sau, gần đầu ra |
| C | (−0,70, −0,62) m | trước, gần đầu vào |
| D | (+0,70, −0,62) m | trước, gần đầu ra |

Băng tải dài 3,2 m, rộng 0,4 m, mặt băng cao 0,80 m, chạy theo chiều +x. Mỗi phía có một
hàng 4 thùng (đỏ, xanh dương, xanh lá, vàng) giữa hai tay; thùng loại hở miệng đặt dưới đầu ra,
kệ chứa vật đặt cạnh đầu vào.

## Băng tải chạy

Băng tải là một vật riêng trên khớp trượt `belt_slide`. Simulator đặt vận tốc khớp bằng
tốc độ băng ở mỗi bước 2 ms; khi băng đã đi được một chu kỳ (0,10 m, đúng bằng khoảng cách
các vạch trên mặt băng) thì lùi về đúng một chu kỳ. Mặt băng đồng nhất nên bước lùi này
không ảnh hưởng tới vật, và vật được kéo đi **chỉ nhờ ma sát tiếp xúc**, như băng tải thật.

- 24 vật (4 màu × hộp/trụ/cầu × 2) chờ trên **kệ chứa** cạnh đầu vào.
- Mỗi `spawn_period_s` giây, bộ cấp đặt ngẫu nhiên một vật lên băng tại đầu vào, lệch ngang
  ngẫu nhiên ±0,10 m, góc xoay ngẫu nhiên (seed cố định `spawn_seed`). Nếu vùng đầu vào còn vật
  thì chờ thêm.
- Vật không ai gắp rơi vào **thùng loại** hở miệng ở cuối băng, rồi được đưa về kệ sau 1 s.
  Vật nằm trong thùng màu được tính là đã phân loại; khi kệ hết vật, vật nằm thùng lâu nhất
  được đưa về kệ.

| Tham số ROS | Mặc định | Ý nghĩa |
| --- | --- | --- |
| `belt_speed` | 0.10 | Tốc độ băng (m/s, 0–0,5), đổi được khi đang chạy |
| `spawn_period_s` | 3.0 | Thời gian giữa hai lần cấp vật (s), đổi được khi đang chạy |
| `spawn_lateral_jitter_m` | 0.10 | Độ lệch ngang tối đa khi đặt vật |
| `spawn_seed` | 7 | Seed ngẫu nhiên của bộ cấp |
| `conveyor_running` | true | Băng chạy ngay khi mở |

Giao diện ROS 2:

- Topic `conveyor/status` (`std_msgs/String`, JSON): tốc độ, số vật đã cấp/loại/phân loại, và mọi vật
  đang trên băng với tên, màu, hình, vị trí, vận tốc. Mỗi vật còn có topic `<tên vật>/pose`.
- Service `conveyor/start`, `conveyor/stop` (`std_srvs/Trigger`).
- Khi có `record_directory`: `conveyor_events.jsonl` (cấp, loại, phân loại, trả về kệ) và
  `conveyor_items.csv` (vị trí, vận tốc, trạng thái từng vật ở 20 Hz).

Kết quả chạy thử 180 s, tốc độ 0,10 m/s ([belt_test_summary.json](../results/quad_arm_conveyor/belt_test_summary.json)):
60 vật được cấp, 49 vật đã rơi vào thùng loại, không vật nào rơi ra ngoài; vận tốc vật trên băng
0,0997–0,1004 m/s với cả hộp, trụ và cầu; vật trôi ngang tối đa 0,03 mm mỗi lượt; mỗi vật đi hết
băng trong khoảng 32 s. Với SMC 24 khớp, simulator vẫn chạy đúng thời gian thực.

Sorter bốn tay nằm trong `planner/conveyor_sorting.py`; thư viện dùng chung riêng nằm tại `src/quadarm/`.
Planner sorter không phụ thuộc cuRobo/CUDA: nó dùng IK Jacobian MuJoCo, thử waypoint vòng tránh và kiểm
tra va chạm trong MuJoCo. Scheduler bỏ khóa vùng gắp, dùng cửa sổ tầm với chồng lấn, ưu tiên màu theo tay
và lưu đặt chỗ TCP theo thời gian mô phỏng. Mỗi lượt ghi kết quả vào `report.json`; mặc định phiên chỉ
được báo thành công khi đạt `min_sorted` lượt gắp vật lý và phân loại đúng.

Thư viện `quadarm` hiện có header C++17/Eigen cho quỹ đạo quintic, reservation không gian-thời gian và
chấm điểm chia việc. Đây là nền móng; IK giải tích UR10e, RRT-Connect và controller super-twisting chưa
được tích hợp/đối chiếu, và sorter vẫn dùng SMC C++ hiện tại để bám quỹ đạo.

## Lệnh thường dùng

```bash
./scripts/build.sh                                            # sau khi sửa C++/model
./scripts/quad_arm/conveyor_preview.sh                        # mở trạm, băng tải chạy
./scripts/quad_arm/conveyor_preview.sh belt_speed:=0.2 spawn_period_s:=2.0
./scripts/quad_arm/conveyor_sort.sh run_seconds:=180.0       # chạy sorter bốn tay, lưu reports/conveyor/latest
./scripts/quad_arm/conveyor_sort.sh run_seconds:=30 min_sorted:=1 headless:=true exit_when_done:=true
ros2 service call /conveyor/stop std_srvs/srv/Trigger          # dừng băng (start để chạy lại)
ros2 param set /dual_arm_mujoco belt_speed 0.15                # đổi tốc độ khi đang chạy
ros2 topic echo /conveyor/status                               # trạng thái băng và các vật
.venv/bin/python scripts/quad_arm/generate_conveyor_scene.py  # sinh lại scene + conveyor_layout.json
```

## Đo khả thi (số liệu của bài báo)

Bài báo được đo khi băng còn đứng yên và 8 vật nằm sẵn trên băng; scene hiện tại đã khác
(băng chạy, vật nằm trên kệ), nên chạy lại các lệnh dưới đây sẽ cho số hơi khác.

```bash
.venv/bin/python scripts/quad_arm/conveyor_feasibility.py reach   # bản đồ tầm với
.venv/bin/python scripts/quad_arm/conveyor_feasibility.py plan    # lập quỹ đạo đơn tay, 24 DOF, tuần tự
# chạy conveyor_sort.sh với SMC + ghi dữ liệu vào reports/conveyor/<run>, rồi:
.venv/bin/python scripts/quad_arm/conveyor_feasibility.py execute
.venv/bin/python scripts/quad_arm/conveyor_feasibility.py evaluate --run reports/conveyor/<run>
```

Kết quả lưu ở [results/quad_arm_conveyor/](../results/quad_arm_conveyor/).
Bài báo: [papers/quad_arm_conveyor/](../papers/quad_arm_conveyor/README.md).

## Tệp liên quan

- [Sinh scene](../scripts/quad_arm/generate_conveyor_scene.py)
- [Scene MuJoCo](../src/dual_arm_mujoco/models/conveyor_scene.xml) và [bố trí JSON](../src/dual_arm_mujoco/models/conveyor_layout.json)
- [Đo khả thi](../scripts/quad_arm/conveyor_feasibility.py)
- [Bộ điều khiển băng tải và cấp vật (C++)](../src/dual_arm_mujoco/src/conveyor_control.hpp)
- [Test](../tests/test_conveyor_scene.py)
