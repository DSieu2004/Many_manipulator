# Tay máy UR10e đa tay — ROS 2, MuJoCo, cuRobo và SMC

Workspace mô phỏng nhiều tay **UR10e + Robotiq 2F-85** trên ROS 2 Humble, MuJoCo 3.17,
cuRobo (lập quỹ đạo trên GPU) và bộ điều khiển trượt SMC. Có hai project dùng chung một hạ tầng:

| Project | Nội dung | Trạng thái | Bài báo |
| --- | --- | --- | --- |
| **A. Hai tay lắp bu-lông** | Tay trái cấp ốc, tay phải nhận và vặn 6 bu-lông | Hoàn thành | [PDF](papers/dual_arm_assembly/build/dual_arm_report.pdf) |
| **B. Bốn tay phân loại trên băng tải** | 4 tay quanh băng tải, gắp vật bỏ vào thùng theo màu | Đã có sorter trong mô phỏng; cần chạy xác nhận tỷ lệ gắp/phân loại | [PDF tiếng Việt](papers/quad_arm_conveyor/build/conveyor_report.pdf) · [PDF English](papers/quad_arm_conveyor/build/conveyor_report_en.pdf) |

## Cấu trúc thư mục

```text
src/dual_arm_mujoco/     Mã nguồn ROS 2 dùng chung (simulator C++ N tay, SMC, planner Python, model, launch)
scripts/                 Script dùng chung: build.sh, setup_deps.sh, setup_curobo.sh, clean_logs.py
scripts/dual_arm/        Project A: chạy lắp ráp, demo gắp-thả hộp, sinh scene, đánh giá
scripts/quad_arm/        Project B: xem trạm băng tải, sinh scene, đo khả thi
docs/setup.md            Cài đặt môi trường (dùng chung)
docs/dual_arm/           Tài liệu project A: lắp ráp, phối hợp, SMC, demo hộp
docs/quad_arm_conveyor.md  Tài liệu project B
papers/dual_arm_assembly/  Bài báo LaTeX project A (+ build.sh)
papers/quad_arm_conveyor/  Bài báo LaTeX project B, bản Việt và Anh (+ build.sh)
results/dual_arm/        Kết quả đã lưu của project A: cooperative/, smc/, pd_baseline/
results/quad_arm_conveyor/ Kết quả đã lưu của project B
reports/                 Dữ liệu thô 500 Hz của từng lần chạy (có thể bị dọn tự động)
tests/                   Unit test và integration test
```

`build/`, `install/`, `log/` do colcon sinh ra; `.deps/` và `.venv/` là thư viện đã cài. Không cần sửa các thư mục này.

---

# Project A — Hai tay lắp bu-lông

Hai tay gắp bu-lông từ khay phía sau và vặn vào đồ gá giữa bàn, tổng cộng sáu bu-lông.
**Tay trái cấp ốc, tay phải nhận và lắp/vặn**; trong lúc tay phải vặn, tay trái chuẩn bị
con tiếp theo qua ổ trung chuyển một vị trí. Đồ thị cập nhật trực tiếp trong lúc robot chạy.

## 1. Chạy project

Trên máy đã cài môi trường và build, chạy từ thư mục workspace:

```bash
./scripts/dual_arm/assemble.sh
```

Chương trình mở hai cửa sổ cạnh nhau:

- **MuJoCo:** mô phỏng hai tay gắp và lắp bu-lông.
- **Live control signals:** đồ thị vị trí, vận tốc, mô-men và mặt trượt SMC.

Đồ thị dùng **nền trắng**, **setpoint xanh lam nét đứt**, **actual đỏ**.
Khi hoàn tất, hai cửa sổ giữ nguyên kết quả để xem lại. Đóng cửa sổ MuJoCo để thoát;
đóng phiên cũ trước khi chạy lại.

Nếu vừa sửa mã C++ hoặc model, build lại trước:

```bash
./scripts/build.sh
./scripts/dual_arm/assemble.sh
```

Máy mới chưa cài môi trường: xem [hướng dẫn cài đặt](docs/setup.md).

## 2. Các tùy chọn thường dùng

**Thử hai bu-lông để quan sát hai tay hỗ trợ nhau:**

```bash
./scripts/dual_arm/assemble.sh job_limit:=2
```

**Chọn lại controller PD để đối chiếu:**

```bash
./scripts/dual_arm/assemble.sh controller:=pd
```

**Chạy chậm hơn:**

```bash
./scripts/dual_arm/assemble.sh speed_scale:=1.0
```

Mặc định là `controller:=smc`, `speed_scale:=2.0`. Hệ số tốc độ hỗ trợ từ 0,5 đến 2,0.

**Chạy không mở giao diện và tự thoát khi xong:**

```bash
./scripts/dual_arm/assemble.sh headless:=true exit_when_done:=true
```

## 3. Luồng hoạt động

**Tay trái:** gắp ốc → đặt vào ổ trung chuyển → rút khỏi vùng → chuẩn bị con kế tiếp.

**Tay phải:** nhận ốc → chuyển tới lỗ → căn ren → vặn → thả → nhận con tiếp theo.
Hai tay có tiến trình riêng; chỉ chờ nhau khi vật hoặc vùng trung chuyển chưa sẵn sàng.

Xem [logic phối hợp và điều kiện chuyển bước](docs/dual_arm/cooperation.md). Chế độ cũ còn
để đối chiếu: `./scripts/dual_arm/assemble.sh workflow:=paired`.

| Thành phần | Nhiệm vụ |
| --- | --- |
| **cuRobo / GPU** | Lập quỹ đạo phối hợp 12 khớp và kiểm tra va chạm |
| **SMC / C++** | Tính mô-men bám quỹ đạo ở bước mô phỏng 2 ms, tương đương 500 Hz |
| **MuJoCo / CPU** | Tính động lực học, tiếp xúc và ma sát |
| **OpenGL / RTX 4050** | Hiển thị scene |
| **Qt / PyQtGraph** | Vẽ đồ thị real-time, mục tiêu cập nhật 10 Hz |

SMC điều khiển 12 khớp chính; gripper và spindle có actuator riêng.
[Đọc thuật toán, thông số và lý thuyết SMC](docs/dual_arm/smc.md).

Ren dùng mô hình ràng buộc bước ren **4 mm/vòng**, hành trình **20 mm**, tương ứng
**5 vòng**. Xem [bố trí và giới hạn mô hình lắp ráp](docs/dual_arm/assembly.md).

## 4. Xem kết quả và dữ liệu

| Cần xem gì? | Mở ở đâu? |
| --- | --- |
| **Phối hợp cấp ốc – lắp ốc** | [results/dual_arm/cooperative/README.md](results/dual_arm/cooperative/README.md) |
| **Đồ thị và benchmark SMC** | [results/dual_arm/smc/README.md](results/dual_arm/smc/README.md) |
| Các đồ thị PD trước khi chuyển sang SMC | [results/dual_arm/pd_baseline/README.md](results/dual_arm/pd_baseline/README.md) |
| CSV, quỹ đạo và log của phiên mới nhất | `reports/assembly/latest/` |

Một phiên SMC **của chế độ cũ hai tay lắp theo cặp** đã kiểm chứng: **6/6 bu-lông**, khoảng **124,7 giây mô phỏng**,
sai số bám RMS tổng hợp khoảng **0,003°**. Chi tiết nằm trong
[báo cáo SMC](results/dual_arm/smc/README.md).

Dữ liệu gốc được ghi đủ ở **500 Hz**, gồm cả lúc di chuyển, kẹp và chờ planner.
Các file chính trong thư mục phiên chạy:

- `control_signals.csv`: tham chiếu, trạng thái khớp, mặt trượt và mô-men điều khiển.
- `raw_state.csv`: toàn bộ trạng thái và lực của model.
- `report.json`: kết quả tác vụ; xem trường `success` để biết nhiệm vụ có đạt không.
- `recording.json`: số mẫu, đơn vị và thông số controller.
- `plans/`: các quỹ đạo đã gửi tới bộ điều khiển.
- `cooperation_events.jsonl`: sự kiện cấp/nhận ốc, vai trò hai tay và khóa vùng trung chuyển.

**Chính sách lưu trữ:** sau một phiên thành công, `assemble.sh` dọn **mọi** phiên cũ
trong `reports/` (kể cả `reports/conveyor/` của project B) và log build cũ.
Thư mục **`results/` được giữ lại** để lưu đồ thị.

## 5. Thao tác trong MuJoCo

| Thao tác | Chức năng |
| --- | --- |
| `Space` | Tạm dừng / tiếp tục |
| Kéo chuột trái | Xoay camera |
| Kéo chuột phải | Di chuyển camera |
| Cuộn chuột | Phóng to / thu nhỏ |
| `Esc` | Đóng cửa sổ MuJoCo và kết thúc phiên |

Trong phiên có ghi dữ liệu, phím `R` được khóa để giữ trục thời gian liên tục.

## 6. Các demo gắp-thả hộp

Đây là các chế độ đối chiếu riêng. **Để chạy trạm lắp bu-lông SMC hiện tại, dùng `assemble.sh` ở mục 1.**

| Demo | Lệnh chạy |
| --- | --- |
| Xem scene hộp, chưa chạy tác vụ | `./scripts/dual_arm/preview.sh` |
| Hai tay gắp-thả hộp song song | `./scripts/dual_arm/pick_place_parallel.sh` |
| Hai tay gắp-thả hộp tuần tự | `./scripts/dual_arm/pick_place.sh` |

Chi tiết: [demo hộp, giao diện ROS 2 và kiểm thử](docs/dual_arm/pick_place.md).

---

# Project B — Bốn tay phân loại trên băng tải

Bốn tay A, B (phía sau) và C, D (phía trước) đặt quanh một băng tải dài 3,2 m; mỗi phía có
một hàng 4 thùng màu. Hiện đã có bố trí trạm, hạ tầng điều khiển N tay và phép đo khả thi
(4 tay cùng chuyển động nhanh hơn 3,58 lần so với đi lần lượt). Băng tải đã chạy: vật được cấp
từ kệ, đi theo băng nhờ ma sát ở 0,10 m/s và rơi vào thùng loại nếu không ai gắp. Có sẵn sorter ROS 2 cho 4 tay; cần chạy đánh giá để xác nhận tỷ lệ gắp và phân loại.

```bash
./scripts/quad_arm/conveyor_preview.sh                     # mở trạm, băng tải chạy
./scripts/quad_arm/conveyor_preview.sh belt_speed:=0.2     # băng nhanh hơn
./scripts/quad_arm/conveyor_sort.sh run_seconds:=180.0     # 4 tay tự gắp và phân loại
```

Chi tiết: [docs/quad_arm_conveyor.md](docs/quad_arm_conveyor.md).

---

# Tài liệu và mã nguồn

| Nội dung | Tệp |
| --- | --- |
| Cài đặt, phiên bản thư viện và GPU | [docs/setup.md](docs/setup.md) |
| Project A: bố trí trạm và quy trình lắp ráp | [docs/dual_arm/assembly.md](docs/dual_arm/assembly.md) |
| Project A: controller SMC và chứng minh có điều kiện | [docs/dual_arm/smc.md](docs/dual_arm/smc.md) |
| Project B: trạm băng tải 4 tay | [docs/quad_arm_conveyor.md](docs/quad_arm_conveyor.md) |
| Điều phối tác vụ project A | [assembly.py](src/dual_arm_mujoco/planner/assembly.py) |
| Mô hình scene và cấu hình cuRobo cho N tay | [scene_model.py](src/dual_arm_mujoco/planner/scene_model.py) |
| Luật mô-men SMC | [smc_controller.hpp](src/dual_arm_mujoco/src/smc_controller.hpp) |
| Simulator N tay và action nhóm | [mujoco_viewer.cpp](src/dual_arm_mujoco/src/mujoco_viewer.cpp), [simulation_control.hpp](src/dual_arm_mujoco/src/simulation_control.hpp) |
| Đồ thị real-time | [realtime_plot.py](src/dual_arm_mujoco/planner/realtime_plot.py) |

Model robot dùng **UR10e e-Series** từ [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie).
SDK, mesh và môi trường Python được cài trong workspace; hướng dẫn tải lại nằm trong tài liệu cài đặt.
