# four_arm_sorting: bốn tay UR10e phân loại liên tục, không dùng cuRobo

Thư viện C++17 tự viết (chỉ cần Eigen) cho trạm băng tải 4 tay của project B: động học, động lực học,
kiểm tra va chạm, lập quỹ đạo, phân việc và điều khiển. MuJoCo chỉ làm thế giới mô phỏng; ROS 2 chỉ để
giao tiếp. Không cần GPU để tính toán.

## Chạy

```bash
./src/four_arm_sorting/scripts/build.sh                                        # build package này
./src/four_arm_sorting/scripts/sort.sh                                         # mở cửa sổ, chạy thời gian thực
./src/four_arm_sorting/scripts/sort.sh belt_speed:=0.2 spawn_period_s:=1.3     # nhanh hơn
./src/four_arm_sorting/scripts/bench.sh 600 reports/four_arm_sorting/acceptance 0.15:1.5:1 0.15:1.5:2 0.15:1.5:3
cd build/four_arm_sorting && ctest --output-on-failure                         # test (khoảng 50 s)
```

Trong cửa sổ: **Space** tạm dừng, **1–4** loại tay A–D khỏi dây chuyền hoặc đưa trở lại, chuột để xoay/zoom, **Esc** thoát.

| ROS 2 | Ý nghĩa |
| --- | --- |
| `belt_speed` (0.15), `spawn_period_s` (1.5) | tốc độ băng và nhịp cấp vật, đổi được khi đang chạy: `ros2 param set /four_arm_sorting belt_speed 0.1` |
| `seed`, `run_seconds`, `headless`, `record_directory` | đặt lúc mở |
| `/conveyor/start`, `/conveyor/stop` | chạy, dừng băng (`std_srvs/Trigger`) |
| `/conveyor/status`, `/joint_states`, `/clock` | trạng thái |

## Cách hoạt động

1. **Đặt chỗ không gian–thời gian** (`planner`): mỗi tay luôn có một quỹ đạo đã cam kết, kết thúc đứng yên.
   Chuyển động mới chỉ được nhận nếu cách các tay khác ít nhất 4 cm *tại cùng thời điểm*. Nhờ vậy không phải
   khóa vùng gắp, bốn tay làm việc cùng lúc. Planner đồng thời dự đoán vị trí các vật khác đang chạy trên băng
   theo vận tốc quan sát được và tránh chúng; vật mục tiêu được phép tiếp xúc với gripper khi gắp. Vật mới cấp
   lên băng được tính lại ở lượt lập kế hoạch tiếp theo.
2. **Phân việc** (`coordinator`): khoảng 0,6 s trước khi một tay rảnh, cả bốn tay được ghép với các vật trên băng.
   Vật được chia đều giữa cặp đầu băng (A, C) và cặp cuối băng (B, D).
3. **Gắp vật đang chạy**: dự đoán theo vận tốc đo được của từng vật; gripper đi cùng vật khi hạ, kẹp, nhấc.
   Vật lệch quá 12 mm so với dự đoán thì hủy và chọn lại.
4. **Điều khiển** (`controller`): super-twisting SMC ở 500 Hz với mô hình động lực học riêng.
5. **An toàn**: bộ quan sát động lượng ước lượng lực ngoài. Có va chạm lạ thì tay phanh dọc quỹ đạo của nó,
   tay nào bị vướng cũng dừng theo, sau 1 s tự làm tiếp.

| Thư mục | Nội dung |
| --- | --- |
| `include/four_arm_sorting`, `src` | thư viện, không phụ thuộc MuJoCo hay ROS |
| `app/cell.*` | trạm mô phỏng: băng, cấp vật, gripper, đếm kết quả, giám sát va chạm, tạo sự cố |
| `app/node.cpp`, `app/bench.cpp`, `app/controller_bench.cpp` | node ROS 2 có cửa sổ, chạy nhanh không cửa sổ, so sánh bộ điều khiển |
| `test` | so thư viện với MuJoCo; phân loại và 4 loại sự cố |

## Kết quả

Số liệu gốc: [results/quad_arm_conveyor/four_arm_sorting](../../results/quad_arm_conveyor/four_arm_sorting).
Mỗi lượt 10 phút mô phỏng, mỗi cấu hình 3 seed (số vật là tổng 3 lượt).

| Băng 0,15 m/s, nhịp cấp | Đúng | Sai thùng | Trượt | Vật/phút |
| --- | --- | --- | --- | --- |
| 1,5 s | 1180 | 0 | 0 | 39,3 |
| 1,3 s | 1350 | 0 | 6 (0,4 %) | 45,0 |
| 1,2 s | 1425 | 0 | 43 (2,9 %) | 47,5 |
| 1,1 s | 1489 | 0 | 104 (6,4 %) | 49,6 |

Trong 78 lượt không có vật sai thùng và không có va chạm giữa các tay. Ở nhịp 1,5 s, cả bốn tay cùng chuyển động
71 % thời gian. Bộ quan sát dừng nhầm 5 lần (tay đang chạm vật lúc gắp), lần nào cũng tự chạy tiếp.

Đối chứng `--reservation swept` (giữ cả vùng quét của tay khác, không xét thời gian), 4 tay ở 1,1 s:
44,4 vật/phút và trượt 15,8 %, so với 49,6 và 6,4 %.

Chạy lại toàn bộ thí nghiệm của bài báo (78 lượt, hơn một giờ):

```bash
python3 src/four_arm_sorting/scripts/paper_runs.py
```

Bộ điều khiển mới so với SMC lớp biên (tải và lực đẩy không báo trước), sai số đầu tay:

| | SMC cũ (20/20/8) | SMC lớp biên cùng Λ, Ks, φ, Kr = 16 | super-twisting |
| --- | --- | --- | --- |
| không tải, trung bình | 0,06 mm | 0,06 mm | 0,05 mm |
| tải 5 kg, trung bình | 6,0 mm | 0,56 mm | 0,07 mm |
| đẩy 60 N, trung bình | 2,46 mm | 0,57 mm | 0,62 mm |
| đẩy 60 N, đỉnh | 43,5 mm | 12,8 mm | 15,4 mm |
| đẩy 60 N, đổi mô-men mỗi 2 ms | 0,13% | 0,40% | 0,18% |

Super-twisting hơn ở chỗ triệt được tải không đổi và mô-men mượt hơn khi bị đẩy. Chỉ riêng lực đẩy thì luật lớp
biên chỉnh cùng hệ số cho sai số nhỏ hơn một chút.

## Giới hạn

- Chỉ trong mô phỏng. Vị trí, vận tốc và màu vật đọc từ MuJoCo, chưa có camera.
- Thùng nhỏ nên tự lấy bớt vật khi đủ 3 vật, như thể thùng đầy được thay.
- Đường tránh được chọn từ một họ đường vòng cố định, không có RRT-Connect dự phòng. Nếu không đường nào hợp lệ
  thì vật được để cho tay khác hoặc lần thử sau.
- Dừng an toàn giới hạn thời gian va chạm, không giới hạn lực.
- Gắp hụt ở gần cuối băng thì có thể mất vật đó nếu các tay phía sau đang bận.
