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

Sorter của project B là package `four_arm_sorting`, tự viết hoàn toàn (IK giải tích, đặt chỗ không gian–thời gian, super-twisting SMC), không dùng cuRobo. Đã đo 10 phút × 3 seed ở nhịp 1,5 s: 1180 vật đúng thùng, 0 sai, 0 trượt.
Xem [src/four_arm_sorting/README.md](../src/four_arm_sorting/README.md).

## Lệnh thường dùng

```bash
./scripts/build.sh                                                                  # sau khi sửa C++/model
./src/four_arm_sorting/scripts/build.sh && ./src/four_arm_sorting/scripts/sort.sh   # 4 tay tự gắp và phân loại
./src/four_arm_sorting/scripts/sort.sh bin_capacity:=3                              # khay đầy sau 3 vật rồi được thay
ros2 service call /conveyor/stop std_srvs/srv/Trigger                               # dừng băng (start để chạy lại)
ros2 param set /dual_arm_mujoco belt_speed 0.15                                     # đổi tốc độ khi đang chạy (viewer cũ)
```

Số liệu của bài báo nằm ở [results/quad_arm_conveyor/](../results/quad_arm_conveyor/); xem [papers/quad_arm_conveyor/](../papers/quad_arm_conveyor/README.md).
Scene `conveyor_scene.xml` và `conveyor_visuals.xml` nay được sửa tay (visuals do `src/dual_arm_mujoco/tools/make_factory_visuals.py` sinh); không còn script sinh scene từ đầu.

## Tệp liên quan

- [Scene MuJoCo](../src/dual_arm_mujoco/models/conveyor_scene.xml) và [bố trí JSON](../src/dual_arm_mujoco/models/conveyor_layout.json)
- [Bộ điều khiển băng tải và cấp vật (C++)](../src/dual_arm_mujoco/src/conveyor_control.hpp)
- [Test](../tests/test_conveyor_scene.py)
