# Kết quả controller SMC

Controller SMC mô-men trực tiếp cho 12 khớp chính của hai UR10e.
Phiên nguồn: **20261030_082408_358051679**; **6/6 bu-lông**, **124,732 giây mô phỏng**,
**62.367 mẫu ở 500 Hz**, không thiếu bước. Nền trắng, setpoint xanh lam và actual đỏ.
Các biểu đồ kiểm chứng dùng dữ liệu ghi từ mô phỏng, không nội suy số đo.

| Nội dung | PNG | PDF |
|---|---|---|
| Vị trí đặt/thực tế và torque tay trái | [PNG](left_control_signals.png) | [PDF](left_control_signals.pdf) |
| Vị trí đặt/thực tế và torque tay phải | [PNG](right_control_signals.png) | [PDF](right_control_signals.pdf) |
| Sai số bám và vận tốc 12 khớp | [PNG](tracking_and_velocity.png) | [PDF](tracking_and_velocity.pdf) |
| Gripper và phối hợp song song | [PNG](gripper_and_parallel_motion.png) | [PDF](gripper_and_parallel_motion.pdf) |
| Góc spindle, torque, độ sâu và sai số ren | [PNG](assembly_signals.png) | [PDF](assembly_signals.pdf) |
| Mặt trượt s và lớp biên ±phi | [PNG](smc_sliding_surfaces.png) | [PDF](smc_sliding_surfaces.pdf) |
| Các thành phần mô-men SMC | [PNG](smc_torque_components.png) | [PDF](smc_torque_components.pdf) |
| Benchmark cùng tham chiếu/nhiễu: PD cũ vs SMC | [PNG](pd_vs_smc_tracking.png) | [PDF](pd_vs_smc_tracking.pdf) |

[Ảnh cửa sổ real-time](realtime_plot.png), [báo cáo nhiệm vụ](report.json),
[metrics SMC từng khớp](smc_metrics.json), [kiểm chứng](validation.json),
[thông số recorder](recording.json), [nguồn dữ liệu](source_recording.json),
[benchmark chi tiết](benchmark_summary.json), [CSV benchmark PD](benchmark/pd_tracking.csv),
[CSV benchmark SMC](benchmark/smc_tracking.csv).

Sai số bám RMS tổng hợp của nhiệm vụ: **5,2743 × 10⁻⁵ rad ≈ 0,00302°**;
sai số đỉnh **2,7915 × 10⁻⁴ rad**. Không có mẫu bão hòa mô-men trong phiên này.
Thông số: Lambda=16, K_s=12, K_r=8, phi=0,04. Mô hình actuator PD chính đã được tắt.

Benchmark là một kịch bản mô phỏng riêng: cùng quỹ đạo sin³ 8 s rồi giữ tư thế,
cùng sai số đầu 0,02 rad, xung nhiễu ±2 Nm trong 2,5–3,5 s và cùng giới hạn torque.
PD dùng servo native Kp=5000, Kv=500, bù bias và cap tổng torque để giữ tính chất
implicit damping của baseline. RMSE benchmark: PD **0,0077602 rad**; SMC
**0,0013616 rad**. Đây là so sánh với cấu hình PD cũ ở kịch bản đó, không phải
kết luận SMC tốt hơn mọi bộ PD/CTC đã chỉnh tối ưu.

Đọc [thuật toán và lý thuyết SMC](../../../docs/dual_arm/smc.md) để biết quy ước dấu,
phương trình mô-men, điều kiện Lyapunov và giới hạn của mô hình ren giảm bậc.
