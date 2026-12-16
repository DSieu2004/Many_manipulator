> **Mặc định hiện tại:** tay trái cấp ốc, tay phải nhận để lắp/vặn.
> Xem [quy trình phối hợp mới](cooperation.md). Bố trí và chu trình theo cặp bên dưới
> mô tả chế độ đối chiếu `workflow:=paired`.

# Trạm lắp bu-lông bằng hai UR10e

Chạy từ workspace:

```bash
./scripts/build.sh
./scripts/dual_arm/assemble.sh
```

Chạy không mở cửa sổ và tự thoát sau khi hoàn tất:

```bash
./scripts/dual_arm/assemble.sh headless:=true exit_when_done:=true
```

Thử một cặp: thêm `pair_limit:=1`. Mặc định chạy ba cặp, sáu bu-lông.
Mỗi lần chạy tạo thư mục riêng dưới `reports/assembly/`; `latest` trỏ tới lần gần nhất.
Sau một phiên thành công, tự xóa các phiên cũ trong `reports/` và log build cũ,
chỉ giữ phiên assembly mới nhất và log build mới nhất. Log ROS và console của
phiên mới nằm ngay trong thư mục dữ liệu đó. Không xóa mã nguồn, model hay môi trường.
Dùng ROS domain 72 mặc định để tránh điều khiển nhầm phiên pick-and-place cũ.
MuJoCo hiện cửa sổ sau khi hoàn tất; đóng bằng Esc. Không mở hai phiên assembly
trên cùng ROS domain.

## Controller mặc định

Trạm assembly hiện dùng **SMC mô-men trực tiếp cho 12 khớp**, không chồng lên
PD của các actuator tay. Bộ kẹp và spindle giữ actuator riêng. Xem [tài liệu SMC](smc.md)
để đọc phương trình, gains, chứng minh có điều kiện và kết quả kiểm thử.
`./scripts/dual_arm/assemble.sh controller:=pd` chọn lại controller PD trước đây.

## Đồ thị trực tiếp và tốc độ

Mặc định mở hai cửa sổ cạnh nhau: MuJoCo bên trái và **LIVE control signals**
bên phải. Đồ thị bắt đầu nhận dữ liệu ngay từ bước vật lý đầu tiên, kể cả lúc
cuRobo đang khởi tạo/lập kế hoạch. Không chờ hoàn tất rồi mới vẽ.

Toàn bộ đồ thị dùng **nền trắng**, **setpoint xanh lam nét đứt**, **actual đỏ**.
Các đường actual của nhiều bu-lông phân biệt bằng kiểu nét. Giữ khoảng Y tối
thiểu cho vị trí khớp để không phóng đại nhiễu nhỏ ở cổ tay gần đứng yên.
Có các tab, gồm thêm `SMC sliding surfaces`: vị trí đặt/thực tế của 12 khớp; vận tốc; mô-men PD/FF/tổng; và góc
spindle, mô-men spindle, độ sâu sáu bu-lông, lệnh kẹp. Chọn `30 seconds`,
`60 seconds` hoặc toàn phiên (bộ đệm tối đa 15 phút).

C++ ghi **500 Hz**, flush mỗi **100 ms**. Cửa sổ Qt/PyQtGraph đọc từng dòng CSV
hoàn chỉnh đang được ghi và cập nhật với mục tiêu **10 Hz**. Toàn bộ mẫu gốc vẫn
được lưu; đồ thị dùng downsampling dạng peak để hiển thị khi quá nhiều điểm.
Theo dõi `realtime_status.json`: số mẫu nhận, thời gian mô phỏng, số lần refresh
trước khi đóng recorder. `realtime_plot.png` là ảnh chụp cửa sổ live, không phải
một lượt vẽ báo cáo sau nhiệm vụ. Mặc định không gọi bộ vẽ PNG/PDF offline.

Tốc độ mặc định `speed_scale:=2.0`: retime quỹ đạo nhanh hơn, giới hạn tốc độ
khớp 1,1 rad/s và gia tốc 4 rad/s²; rút/hạ thẳng nhanh gấp đôi; năm vòng spindle
còn 16 giây thay vì 32 giây; đóng/mở kẹp cũng dùng hệ số tốc độ tương ứng.
Thời gian lập kế hoạch và kiểm tra va chạm không được tăng tốc giả bằng cách
thay đồng hồ mô phỏng. Có thể dùng lại tốc độ cũ:

```bash
./scripts/dual_arm/assemble.sh speed_scale:=1.0
```

`speed_scale` hỗ trợ 0,5–2,0. Chạy không giao diện sẽ mặc định tắt live plot.
Có thể mở lại monitor cho dữ liệu đang ghi bằng lệnh riêng:

```bash
.venv/bin/python src/dual_arm_mujoco/planner/realtime_plot.py --directory reports/assembly/latest
```

Cần PyQt5 (gói hệ thống `python3-pyqt5`) và `pyqtgraph==0.13.7`; script cài
cuRobo đã bao gồm pyqtgraph. Không mở hai monitor cho cùng thư mục nếu cần
so sánh chính xác bộ đếm refresh trong file trạng thái.

## Bố trí và chu trình

Hai UR10e có Robotiq 2F-85 và một trục xoay bổ sung trên cổ kẹp. Hai đế cách nhau
1,4 m. Khay cấp sáu bu-lông ở phía sau; đồ gá trắng ở giữa có hai cột, mỗi cột
ba lỗ. Tay trái lắp ba bu-lông màu vàng, tay phải lắp ba bu-lông màu thép.
Bu-lông và đầu kẹp được phóng lớn để phù hợp bộ kẹp hiện tại; đây không phải
mô hình CAD theo một tiêu chuẩn kích thước bu-lông cụ thể.

Mỗi cặp thực hiện đồng thời: mở kẹp → tiếp cận → gắp → rút thẳng khỏi lỗ cấp → nâng và xác nhận nhấc
khỏi khay → chuyển trong hai hành lang riêng → căn đầu ren → xoay và hạ theo
bước ren → kiểm tra độ sâu và số vòng → mở kẹp → rút tay → tiếp cận cặp tiếp theo.
Chỉ đỗ tay ở tư thế TCP ban đầu sau cặp cuối; không quay về home giữa các cặp.

cuRoboV2 lập kế hoạch đồng thời 12 khớp trên CUDA. Mỗi đường đi được kiểm tra
lại bằng hình học MuJoCo cho cả hai tay và vật đang mang. Pha đưa xuống trong
lỗ, rút khỏi khay cấp và hạ thẳng vào cửa ren là chuyển động Cartesian cục bộ với Jacobian MuJoCo, giữ nguyên nhánh IK
của tư thế cuRobo đã tới. Một action ROS 2 duy nhất dùng chung thời gian cho
hai tay; hai motor trục xoay dùng cùng đồng hồ vật lý C++.

Các đoạn global + Cartesian của pha tiếp cận được ghép vào **một action**.
Pha chuyển vật ghép hành lang tránh nhau → vị trí trên lỗ → hạ đầu ren vào
**một action** khác. Chỉ kiểm tra settle ở cuối action, không chờ controller
kết thúc tại mỗi waypoint. Rút khỏi khay và nâng dùng một đoạn thẳng duy nhất.
Bộ kẹp không nhận lại lệnh mở nếu đã mở. Các dừng cần thiết khi kẹp, căn ren,
lắp ren và thả vẫn được giữ.

CUDA Graph được bật cho bài toán pose cố định 12 khớp. Lần đầu cần capture;
các lần sau tái sử dụng graph. Đoạn đỗ tay cuối cũng dùng pose planning, tránh
chuyển sang cspace mode vì cuRobo 0.8 chưa hỗ trợ reset graph ở chuyển đổi này.
IK Cartesian chỉ tính kinematics/Jacobian, kiểm tra quỹ đạo chỉ tính tiếp xúc
hình học; không giải động lực học và ràng buộc ren cho từng mẫu giả định.
Solver động lực học thật vẫn chạy đầy đủ ở C++ mỗi 2 ms.

Trước khi bắt ren, kiểm tra vị trí đầu shaft thực đo. Nếu sai lệch còn trên
0,8 mm, chạy hiệu chỉnh ngắn; ngưỡng admission 1,5 mm vẫn giữ nguyên. Không
bỏ qua kiểm tra va chạm hoặc nới điều kiện thành công để tăng tốc.

## Mô hình ren và giới hạn

MuJoCo giải tiếp xúc và ma sát thật giữa hai má kẹp và bu-lông. Không hàn bu-lông
vào kẹp và không cập nhật trực tiếp vị trí bu-lông trong vòng điều khiển.

Ren dùng mô hình giảm bậc: một carriage có khớp trượt và khớp quay được nối bởi
ràng buộc equality tuyến tính:

```
depth = pitch × rotation / (2π)
pitch = 0,004 m/vòng
depth đích = 0,020 m = 5 vòng
```

Sau khi cả hai bu-lông ở gần cửa lỗ, thẳng trục và chạm cả hai má kẹp tương ứng,
service `assembly/engage` mới bật weld giữa bu-lông và carriage ren. Relpose
lấy từ tư thế hiện tại nên việc bật ràng buộc không dịch chuyển tức thời vật.
Weld này mô phỏng sự bắt ren với đồ gá, không thay cho thao tác gắp. Shaft đi
qua lỗ hình học thật; các đường ren nhỏ nhìn thấy chỉ là hình học trang trí.
Ràng buộc ren giữ bu-lông sau khi mở kẹp, tương ứng một mối lắp tự hãm lý tưởng.

Mô hình này phù hợp nghiên cứu điều phối chuyển động, căn lắp và thu thập tín
hiệu điều khiển. Nó không tái hiện tiếp xúc từng sườn ren, chéo ren, biến dạng,
preload hay quan hệ mô-men siết–lực kẹp của mối ghép thật. Mô-men trong dữ liệu
là mô-men motor của trục xoay trong mô phỏng, không phải mô-men siết đã được
hiệu chuẩn cho phần cứng.

MuJoCo physics chạy CPU; OpenGL và cuRobo chạy NVIDIA RTX 4050. Không tuyên bố
rằng toàn bộ solver vật lý C++ chạy CUDA.

Tham khảo cơ chế equality chính thức:
[MuJoCo XML reference](https://mujoco.readthedocs.io/en/stable/XMLreference.html#equality).

## Dữ liệu và đồ thị

Từng bước vật lý 2 ms đều được ghi, gồm khởi tạo, chờ planner, chuyển động,
đóng/mở kẹp và lắp ren. Không nội suy dữ liệu đo:

- `control_signals.csv`: q tham chiếu/thực tế, vận tốc, gia tốc, mô-men PD,
  feedforward và tổng cho 12 khớp; lệnh/lực kẹp; TCP và pose bu-lông; tọa độ,
  vận tốc, lực motor và tham chiếu của các trục xoay/khớp ren; trạng thái bắt ren.
- `raw_state.csv`: toàn bộ qpos/qvel/qacc, ctrl, lực actuator, lực áp ngoài và lực ràng buộc.
- `recording.json`: chu kỳ lấy mẫu, số mẫu, ánh xạ khớp/actuator và chỉ số dữ liệu.
- `plans/*.npz`: thời gian và toàn bộ q tham chiếu từng quỹ đạo.
- `report.json`: kết quả từng vật, sai lệch vị trí, độ sâu, số vòng và sai số helix.
- `realtime_status.json`: trạng thái và số lần cập nhật cửa sổ live.
- `realtime_plot.png`: ảnh chụp giao diện đang vẽ, tự cập nhật trong phiên.
- `console.log`, `ros/`: log của duy nhất phiên mới nhất.
- `cleanup.json`: danh sách phiên/log cũ đã xóa sau khi chạy thành công.

`recording.json` có trạng thái `complete` chỉ có nghĩa là file đã đóng đầy đủ.
Phải đọc `report.json` → `success` để biết toàn bộ nhiệm vụ có đạt hay không.

## Các tệp triển khai

- [Scene và đồ gá](../../src/dual_arm_mujoco/models/assembly_scene.xml)
- [Danh sách công việc](../../src/dual_arm_mujoco/models/assembly_tasks.json)
- [Điều phối cuRobo/ROS 2](../../src/dual_arm_mujoco/planner/assembly.py)
- [Điều khiển spindle và bắt ren C++](../../src/dual_arm_mujoco/src/assembly_control.hpp)
- [Đồ thị trực tiếp](../../src/dual_arm_mujoco/planner/realtime_plot.py)
- [Launch](../../src/dual_arm_mujoco/launch/assembly.launch.py)
- [Sinh scene có thể lặp lại](../../scripts/dual_arm/generate_assembly_scene.py)

Chạy lại script sinh scene khi đổi bố trí; sau đó build workspace để cập nhật
bản cài. Scene pick-and-place cũ vẫn có lệnh chạy riêng.

Vẽ lại toàn bộ đồ thị chỉ từ dữ liệu đã lưu (không cần chạy ROS hoặc planner):

```bash
.venv/bin/python src/dual_arm_mujoco/planner/plot_control_signals.py reports/assembly/latest
```

Kiểm tra phần mềm:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
.venv/bin/python -m unittest discover -s tests -v
RUN_ROS_INTEGRATION=1 ROS_DOMAIN_ID=78 .venv/bin/python -m unittest discover -s tests -p 'test_*bridge.py' -v
```

Các kiểm thử riêng cho assembly kiểm tra: bu-lông ban đầu là vật tự do; lỗ
không chặn shaft tại tư thế lắp; torque làm bu-lông quay và tiến đúng bước ren;
service từ chối bắt ren/quay khi vật còn ở khay. Phiên demo đầy đủ còn kiểm tra
gắp thực tế, căn lỗ, độ sâu/số vòng và pose cuối của cả sáu bu-lông.

## Phiên chạy mới nhất

[Báo cáo](../../reports/assembly/latest/report.json),
[trạng thái cập nhật trực tiếp](../../reports/assembly/latest/realtime_status.json),
[ảnh cửa sổ đồ thị](../../reports/assembly/latest/realtime_plot.png) và
[toàn bộ dữ liệu](../../reports/assembly/latest/) luôn trỏ tới phiên mới nhất.
Các phiên cũ được xóa theo chính sách giữ một phiên, nên không dùng liên kết
cố định tới những thư mục thời gian đã bị xóa.

Phiên tối ưu đã kiểm chứng: **6/6 bu-lông**, **127,000 giây mô phỏng** so với 211,100 giây trước, giảm 39,84% thời gian. Pha chờ lập kế hoạch giảm 65,480 → 14,366 giây; 19 quỹ đạo controller thay cho 33. Ghi đủ **63.501 mẫu ở 500 Hz**, không thiếu bước; cửa sổ cập nhật 1.020 lần trước khi đóng recorder. 21 unit test và 3 kiểm thử tích hợp ROS 2 đạt.
