# SMC cho hai UR10e trong MuJoCo

## Phần đã triển khai

Controller mặc định của trạm assembly là **SMC hỗ trợ mô hình với lớp biên bão hòa**
(model-assisted boundary-layer sliding mode control). Cả 12 khớp chính của hai
UR10e chạy cùng vòng C++ ở bước vật lý 2 ms, tương đương 500 Hz mô phỏng.
Gripper và spindle giữ bộ điều khiển actuator riêng của chúng.

```bash
./scripts/build.sh
./scripts/dual_arm/assemble.sh
```

Đối chiếu controller PD trước đây:

```bash
./scripts/dual_arm/assemble.sh controller:=pd
```

SMC chuyển 12 actuator chính từ servo vị trí sang motor mô-men: gain bằng 1,
bias PD bằng 0, lệnh `ctrl` mang đơn vị Nm. Góc đặt được lưu riêng, không đọc
nhầm lệnh mô-men thành góc. Bù bias nằm trong luật SMC, nên `qfrc_applied` của
12 khớp bằng 0; không cộng thêm một lần bù trọng lực/Coriolis nữa.
Giới hạn mô-men mỗi tay giữ theo model: **330, 330, 150, 56, 56, 56 Nm**.

## Mô hình và quy ước sai số

Gọi q là vector 12 góc khớp, q_d là góc tham chiếu. Chọn:

```math
e=q-q_d,\qquad \dot e=\dot q-\dot q_d,
\qquad s=\dot e+\Lambda e.
```

Mặt trượt là s=0. Khi ở trên mặt trượt:

```math
\dot e=-\Lambda e,
```

nên sai số vị trí giảm theo hàm mũ nếu Lambda dương.

Mô hình cho các khớp chính:

```math
M_{AA}(q)\ddot q+h_A(q,\dot q)-p_A(q,\dot q)=\tau+d_A.
```

- M_AA: khối ma trận quán tính tương ứng 12 khớp được điều khiển.
- h_A: trọng lực, Coriolis và ly tâm (`qfrc_bias`).
- p_A: lực thụ động, gồm damping của khớp (`qfrc_passive`).
- d_A: nhiễu/lực tiếp xúc và phần ghép với các tọa độ không điều khiển bằng SMC,
  như ngón kẹp và spindle. Không dùng lực constraint để triệt tiêu tương tác với vật.

`mj_mulM` tính tích ma trận quán tính với vector gia tốc. Các phần tử của vector
ứng với tọa độ ngoài 12 khớp chính được đặt bằng 0; không giả định rằng gia tốc
thực của các tọa độ đó bằng 0 — ảnh hưởng của chúng được đưa vào d_A.

## Luật điều khiển thực tế

```math
\tau_{eq}=M_{AA}(\ddot q_d-\Lambda\dot e)+h_A-p_A,
```

```math
\tau_{lin}=-M_{AA}K_s s,\qquad
\tau_{sw}=-M_{AA}K_r\operatorname{sat}(s/\phi),
```

```math
\tau_{raw}=\tau_{eq}+\tau_{lin}+\tau_{sw},\qquad
\tau_{cmd}=\operatorname{clip}(\tau_{raw},\tau_{min},\tau_{max}).
```

Saturation tính theo từng khớp:

```math
\operatorname{sat}(z)=
\begin{cases}
-1 & z<-1,\\
z & |z|\leq1,\\
1 & z>1.
\end{cases}
```

Ngoài lớp biên, thành phần switching tác động hết biên độ để kéo s về gần 0.
Trong lớp biên, nó thay đổi liên tục theo s để giảm chattering. Đây là SMC
lớp biên, không phải chuyển mạch `sign(s)` lý tưởng ở tần số vô hạn.

Thông số mặc định dùng cho cả 12 khớp:

| Thông số | Giá trị | Đơn vị | Vai trò |
|---|---:|---|---|
| Lambda | 16 | 1/s | Tốc độ giảm sai số khi gần mặt trượt |
| K_s | 12 | 1/s | Thành phần reaching tuyến tính |
| K_r | 8 | rad/s² | Biên độ reaching bền vững trong không gian gia tốc |
| phi | 0,04 | rad/s | Độ dày lớp biên của s |

Ví dụ đổi tham số, các giá trị phải hữu hạn và dương:

```bash
./scripts/dual_arm/assemble.sh smc_lambda:=16.0 smc_ks:=12.0 smc_kr:=8.0 smc_phi:=0.04
```

Tăng K_r thường tăng khả năng kéo về mặt trượt nhưng cũng tăng nỗ lực điều
khiển; giảm phi tăng độ cứng trong lớp biên và có thể làm nhạy với lấy mẫu/nhiễu.
Gains hiện tại là cấu hình đã kiểm chứng trong mô phỏng này.

## Điều kiện ổn định và giới hạn của kết luận

Khi mô hình tương đương đúng và chưa bão hòa mô-men:

```math
\dot s=-K_s s-K_r\operatorname{sat}(s/\phi)+\delta,
\qquad \delta=M_{AA}^{-1}d_A.
```

Chọn hàm Lyapunov V=0,5 sᵀs:

```math
\dot V=-s^TK_ss-\sum_i K_{r,i}s_i\operatorname{sat}(s_i/\phi_i)+s^T\delta.
```

Nếu |delta_i| <= D_i và K_r,i > D_i, ở ngoài lớp biên thành phần tương ứng có:

```math
s_i\dot s_i\leq-K_{s,i}s_i^2-(K_{r,i}-D_i)|s_i|<0.
```

Điều này cho cơ chế kéo về lớp biên. Trong lớp biên, với nhiễu bị chặn:

```math
\limsup |s_i|\leq\frac{D_i}{K_{s,i}+K_{r,i}/\phi_i},\qquad
\limsup |e_i|\leq\frac{D_i}{\Lambda_i(K_{s,i}+K_{r,i}/\phi_i)}.
```

Đây là kết quả liên tục, có điều kiện, theo từng thành phần. Lớp biên cho sai
số bị chặn dưới nhiễu; không tuyên bố sai số bằng 0 hữu hạn. Trong chương trình
thực tế còn có lấy mẫu 2 ms, clipping mô-men và tiếp xúc/ràng buộc ren. Chưa xác
lập cận D cho mọi tải/nhiễu có thể xảy ra, nên kết quả kiểm thử là bằng chứng cho
các kịch bản đã chạy, không phải chứng minh ổn định toàn cục của mọi tình huống.

## Tham chiếu, dữ liệu và đồ thị

Waypoints vị trí của cuRobo được nội suy **quintic Hermite C2** để có q_d,
dq_d và ddq_d nhất quán. Vận tốc/gia tốc ở đầu và cuối action bằng 0. Các đạo
hàm nội bộ suy ra từ waypoint; không sai phân gia tốc đo của robot để điều khiển.
Các đoạn nối trong cùng action vẫn giữ liên tục tham chiếu.

SMC ghi đủ mỗi 2 ms: q_d, dq_d, ddq_d, e, de, s, tau_eq, tau_lin, tau_sw,
tau_raw, tau_cmd và cờ clipping. Các cột PD/FF cũ bằng 0 khi SMC hoạt động;
không được đọc chúng như thành phần SMC. File `recording.json` ghi loại controller,
đơn vị ctrl và gains. Giữ nguyên màu đồ thị: nền trắng, setpoint xanh, actual đỏ.
Cửa sổ live có thêm tab **SMC sliding surfaces**.

Kết quả/đồ thị xuất nằm ở [results/dual_arm/smc](../../results/dual_arm/smc/README.md). Các file
controller chính:

- [Luật mô-men SMC](../../src/dual_arm_mujoco/src/smc_controller.hpp)
- [Nội suy tham chiếu C2](../../src/dual_arm_mujoco/src/trajectory_reference.hpp)
- [Tích hợp ROS action và controller](../../src/dual_arm_mujoco/src/simulation_control.hpp)
- [Đánh giá số liệu/đồ thị SMC](../../src/dual_arm_mujoco/planner/smc_evaluation.py)

## Kiểm chứng

- C++: chiều mô-men đưa sai số về mặt trượt, giới hạn mô-men, tắt PD ẩn,
  tính liên tục q/dq/ddq của tham chiếu, hồi phục sau nhiễu.
- ROS 2: một goal 12 khớp, ghi góc đặt riêng với mô-men, kiểm tra phương trình
  mặt trượt và tổng các thành phần mô-men từ CSV.
- Toàn nhiệm vụ: ba cặp làm việc song song, kiểm tra gắp bằng tiếp xúc, độ sâu,
  số vòng, pose cuối và đỗ tay.
- Benchmark riêng: cùng mô hình, cùng tham chiếu giải tích sin³, cùng sai số
  đầu 0,02 rad, giới hạn mô-men và xung nhiễu ±2 Nm vào shoulder-pan trong
  2,5–3,5 s. Giữ native PD để implicitfast xử lý đúng đạo hàm damping; không
  thay baseline bằng một PD torque tường minh có thể gây lỗi ổn định số.

Benchmark so sánh với PD cũ Kp=5000, Kv=500 và bù bias, chưa có velocity/
acceleration feedforward. Nó không chứng minh SMC vượt mọi cấu hình PD/CTC đã
được tối ưu. Mô hình ren vẫn là mô hình giảm bậc, không phải tiếp xúc từng sườn ren.

```bash
ctest --test-dir build/dual_arm_mujoco --output-on-failure
source /opt/ros/humble/setup.bash
source install/setup.bash
RUN_ROS_INTEGRATION=1 ROS_DOMAIN_ID=78 .venv/bin/python -m unittest discover -s tests -p 'test_*bridge.py' -v
```

## Tài liệu phương pháp

- [MathWorks: reaching law và boundary layer trong SMC](https://www.mathworks.com/help/slcontrol/ug/design-sliding-mode-control-reaching-law.html)
- [MuJoCo: động lực học, bias, passive force và actuator](https://mujoco.readthedocs.io/en/stable/computation.html)
