# Hai tay hỗ trợ nhau: cấp ốc và lắp/vặn

Phiên nguồn **20261030_155658_338790799**, controller **SMC**, cuRobo trên RTX 4050.
Tay trái cấp cả sáu bu-lông qua ổ trung chuyển; tay phải nhận đúng từng bu-lông và lắp vào lỗ tương ứng.
Đây là giao vật qua ổ gá, chưa có thao tác giữ đồ gá chịu lực hoặc trao trực tiếp giữa hai gripper.

## Kết quả đã kiểm chứng

| Chỉ số | Kết quả |
| --- | --- |
| Lắp hoàn tất | **6/6** |
| Đúng thứ tự, cùng mã vật khi giao/nhận và không trùng quyền sở hữu vùng | Đạt |
| Tay trái chuyển động trong lúc spindle tay phải quay | **46,128 giây** |
| Thời gian ghi toàn phiên, gồm khởi tạo và lập quỹ đạo | 247,416 giây mô phỏng |
| Dữ liệu gốc | 123.709 mẫu / **500 Hz**, không thiếu bước |
| Sai số bám RMS 12 khớp | 0,00003725 rad ≈ 0,00213° |
| Sai số bám khớp lớn nhất | 0,0002712 rad ≈ 0,01554° |
| Sai số đặt cuối lớn nhất XY / Z | 0,801 mm / 0,923 mm |
| Số lần đồ thị cập nhật khi đang ghi | **1.586** |

Thời gian chồng nhau đo từ CSV: action của cả hai tay đang chạy, chuẩn vận tốc
khớp tay trái > 0,01 rad/s và vận tốc spindle phải > 0,05 rad/s.
Không tính thời gian chỉ giữ tư thế vào chỉ số này. Phần cấp ốc được chồng với
phần vặn; lấy ốc ở ổ chung vẫn phải chờ quyền truy cập và xác nhận có vật.

Không so trực tiếp thời gian 247,416 giây với phiên cũ khoảng 124,7 giây:
phiên cũ có **hai tay cùng lắp**, phiên này có **một tay cấp, một tay lắp sáu con**.
Mục tiêu ở đây là phối hợp phụ thuộc vật và phân vai hỗ trợ.

## Đồ thị

| Nội dung | Xem nhanh | Bản PDF |
| --- | --- | --- |
| Vai trò, vận tốc cấp ốc, spindle và phần chồng thời gian | [Timeline](cooperation_timeline.png) | [PDF](cooperation_timeline.pdf) |
| Vị trí và mô-men tay cấp | [Tay trái](left_control_signals.png) | [PDF](left_control_signals.pdf) |
| Vị trí và mô-men tay lắp | [Tay phải](right_control_signals.png) | [PDF](right_control_signals.pdf) |
| Sai số bám và vận tốc hai tay | [Tracking](tracking_and_velocity.png) | [PDF](tracking_and_velocity.pdf) |
| Kẹp và hoạt động hai tay | [Gripper / motion](gripper_and_parallel_motion.png) | [PDF](gripper_and_parallel_motion.pdf) |
| Spindle, độ sâu và sai số ràng buộc ren | [Lắp ren](assembly_signals.png) | [PDF](assembly_signals.pdf) |
| Mặt trượt SMC 12 khớp | [SMC](smc_surfaces.png) | [PDF](smc_surfaces.pdf) |

Nền trắng, setpoint xanh lam nét đứt và actual đỏ. Các file xuất từ dữ liệu
đã lưu để xem lại; cửa sổ real-time vẫn đọc CSV đang tăng trong lúc mô phỏng chạy.
Dòng `Left: feed` trên timeline dùng màu nhạt khi chờ ốc được nhận; vận tốc thực
và trạng thái chồng thời gian nằm ở các đồ thị phía dưới.

[Báo cáo tác vụ](report.json), [kiểm chứng](validation.json),
[sự kiện phối hợp](cooperation_events.jsonl), [bằng chứng cập nhật real-time](realtime_status.json),
[thông số ghi dữ liệu](recording.json), [nguồn và SHA-256](source_recording.json).

CSV và các quỹ đạo gốc ở [phiên nguồn](../../../reports/assembly/latest/).
Giữ đúng phiên nguồn nêu trong metadata khi đối chiếu; liên kết `latest` sẽ đổi
sau mỗi lần chạy. Không chép lặp lại CSV lớn vào thư mục kết quả.

Đã kiểm thử: 26 bài Python, 5 bài tích hợp ROS 2 và 1 bài C++ math;
chạy đủ 6 bu-lông với MuJoCo và cửa sổ đồ thị real-time.
[Đọc cơ chế điều phối](../../../docs/dual_arm/cooperation.md).
