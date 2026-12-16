# Hai tay hỗ trợ nhau: cấp ốc và lắp ốc

Mặc định `./scripts/dual_arm/assemble.sh` dùng quy trình **cooperative**. Tay trái cấp
bu-lông, tay phải nhận đúng bu-lông đó rồi vặn vào lỗ tương ứng. Cả sáu bu-lông
đều đi qua hai tay; không chia thành hai công việc lắp ráp độc lập.

## Chu trình

1. Tay trái gắp một bu-lông từ khay sau bên trái bằng tiếp xúc và ma sát.
2. Tay trái đặt bu-lông vào ổ trung chuyển màu xanh, mở kẹp và rút về vùng riêng.
3. Sau khi kiểm tra vị trí bu-lông, bộ điều phối báo `buffer_ready`.
4. Tay phải lấy bu-lông đó, kiểm tra đã nâng khỏi ổ rồi chuyển tới lỗ lắp.
5. Khi tay phải đã rời vùng trung chuyển và bắt đầu vặn, tay trái chuẩn bị bu-lông tiếp theo.
6. Tay phải hoàn tất 5 vòng / 20 mm, mở kẹp, rút lên rồi nhận bu-lông đã chuẩn bị.

```mermaid
sequenceDiagram
    participant L as Tay trái — cấp ốc
    participant B as Ổ trung chuyển — 1 bu-lông
    participant R as Tay phải — lắp/vặn
    L->>B: Đặt ốc 1, rút khỏi vùng
    B->>R: Cho phép lấy ốc 1
    R->>R: Chuyển tới lỗ, căn và bắt đầu vặn
    par Các việc khác nhau diễn ra cùng lúc
        R->>R: Vặn ốc 1
    and
        L->>B: Gắp và chuẩn bị ốc 2
    end
    R->>B: Nhận ốc 2 sau khi hoàn tất ốc 1
```

Mã bu-lông `bolt_left_*` / `bolt_right_*` chỉ cột lỗ trên đồ gá; cả hai nhóm
đều được tay trái cấp và tay phải lắp trong chế độ cooperative.

Đây là **trung chuyển qua ổ gá**, không phải trao trực tiếp giữa hai gripper.
Quy trình hiện tại chưa có thao tác một tay giữ chi tiết chịu lực cho tay kia.

## Điều kiện phối hợp

- Ổ chứa tối đa một bu-lông; không ghi đè khi đầy, không lấy khi rỗng.
- Vùng trung chuyển có khóa sở hữu: chỉ một tay được vào mỗi lần. Tay cấp
  phải rút ra trước khi tay nhận tiếp cận; tay nhận phải ra khỏi vùng trước
  khi tay cấp quay lại.
- Hai tay có action chuyển động và kẹp riêng. Hoàn tất một bước của tay trái
  không đòi tay phải cũng hoàn tất cùng bước đó.
- Lệnh vặn riêng cho tay phải; chỉ bắt ren khi đầu bu-lông đúng vị trí,
  trục được căn và hai pad thực sự tiếp xúc với bu-lông.
- Trước khi gửi chuyển động, kiểm tra hình học cả hai tay cùng thời điểm,
  kể cả chuyển động còn chạy của tay kia và vật đang cầm. Khi tay phải đang
  vặn, quỹ đạo cấp ốc phải có khoảng hở lấy mẫu ít nhất 12 cm với tay phải.
- Khối bao kín đồ gá của planner sẽ lấp cả lỗ ren. Trong lúc đã bắt ren,
  bỏ khối bao này khỏi bài toán cuRobo để tránh báo va chạm giả; bước kiểm tra
  MuJoCo vẫn dùng hình học đồ gá và lỗ thật trước khi chấp nhận quỹ đạo.

Kiểm tra quỹ đạo là kiểm tra hình học có lấy mẫu, không phải chứng minh an toàn
liên tục cho robot thật. Thời điểm tay kia được dự báo từ feedback action và
quỹ đạo đã chấp nhận. SMC vẫn điều khiển mô-men 12 khớp ở 500 Hz;
cuRobo vẫn lập quỹ đạo bằng CUDA. Mô hình ren vẫn là ràng buộc xoắn ốc rút gọn,
không mô phỏng tiếp xúc hình học từng vòng ren.

## Chạy và theo dõi

```bash
./scripts/build.sh
./scripts/dual_arm/assemble.sh
# Thử 2 bu-lông để quan sát cấp ốc chồng thời gian vặn:
./scripts/dual_arm/assemble.sh job_limit:=2
# Quy trình cũ, hai tay lắp độc lập theo cặp, để đối chiếu:
./scripts/dual_arm/assemble.sh workflow:=paired pair_limit:=1
```

Đồ thị tiếp tục cập nhật trực tiếp, nền trắng, setpoint xanh và actual đỏ.
`cooperation_events.jsonl` ghi thời gian mô phỏng, vai trò từng tay, mã bu-lông,
trạng thái ổ và chủ sở hữu vùng. `report.json` chứa cùng các sự kiện và kết quả
kiểm tra vật lý. CSV 500 Hz lưu cả hai tay, spindle, độ sâu và tín hiệu SMC.

Quy trình này có một tay lắp thay vì hai tay lắp: không dùng thời gian của chế
độ hai tay lắp độc lập để kết luận rằng phân vai hỗ trợ luôn nhanh hơn. Phần
chồng thời gian có ích ở đây là **chuẩn bị ốc tiếp theo trong lúc vặn ốc hiện tại**.

## Xuất kết quả của phiên vừa chạy

```bash
.venv/bin/python scripts/dual_arm/evaluate_cooperation.py reports/assembly/latest
```

Lệnh kiểm tra đúng thứ tự giao/nhận cùng mã bu-lông, quyền sở hữu vùng và tính
liên tục của dữ liệu 500 Hz; đo thời gian tay trái thực sự chuyển động trong
lúc spindle tay phải thực sự quay. Kết quả lưu trong
[results/dual_arm/cooperative](../../results/dual_arm/cooperative/), gồm timeline phối hợp, tín hiệu
điều khiển, mặt trượt SMC và số liệu kiểm chứng.
