# Đồ thị kết quả

Phiên nguồn: **20261029_155503_901448651** — hai tay UR10e lắp thành công **6/6 bu-lông**.
Thời gian mô phỏng: **127 giây**, **63.501 mẫu**, tần số **500 Hz**, không thiếu bước vật lý.

Các đồ thị bao gồm toàn bộ thời gian khởi tạo, chờ lập kế hoạch, chuyển động,
gắp/thả và lắp ren. Nền trắng, setpoint xanh lam nét đứt, actual đỏ.

| Đồ thị | PNG để xem nhanh | PDF để in/chèn báo cáo |
|---|---|---|
| Vị trí đặt/thực tế và mô-men 6 khớp tay trái | [PNG](left_control_signals.png) | [PDF](left_control_signals.pdf) |
| Vị trí đặt/thực tế và mô-men 6 khớp tay phải | [PNG](right_control_signals.png) | [PDF](right_control_signals.pdf) |
| Sai số bám và vận tốc 12 khớp | [PNG](tracking_and_velocity.png) | [PDF](tracking_and_velocity.pdf) |
| Lệnh kẹp và trạng thái chuyển động song song | [PNG](gripper_and_parallel_motion.png) | [PDF](gripper_and_parallel_motion.pdf) |
| Góc xoay, mô-men spindle, độ sâu và sai số bước ren | [PNG](assembly_signals.png) | [PDF](assembly_signals.pdf) |

[Ảnh cửa sổ đồ thị real-time](realtime_plot.png) được chụp từ ứng dụng đang chạy.
Các PNG/PDF trong bảng là bản xuất từ dữ liệu đã lưu để xem lại và dùng trong báo cáo;
việc xuất file không thay đổi luồng vẽ real-time của chương trình.

[Báo cáo nhiệm vụ](report.json), [kiểm chứng](validation.json),
[thông số ghi dữ liệu](recording.json), [nguồn và checksum dữ liệu](source_recording.json).

Dữ liệu CSV gốc được giữ ở thư mục phiên nguồn, không chép thêm vào đây để tiết kiệm dung lượng.
Thư mục `results` nằm ngoài vùng tự dọn `reports`/`log`, nên đồ thị này vẫn được giữ khi chạy phiên mới.

Xuất lại đồ thị của phiên mới nhất từ thư mục workspace:

```bash
.venv/bin/python src/dual_arm_mujoco/planner/plot_control_signals.py reports/assembly/latest --output results
```

Lệnh trên cập nhật PNG/PDF và `signal_summary.json`; metadata trong thư mục này
mô tả phiên đã lưu hiện tại, cần cập nhật tương ứng nếu thay sang một phiên khác.

## Controller SMC mới

[Kết quả controller SMC](../smc/README.md) gồm các đồ thị mới, metrics và benchmark PD–SMC.
Các đồ thị ở thư mục gốc này được giữ làm kết quả PD trước khi chuyển controller.
