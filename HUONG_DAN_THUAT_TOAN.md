# Mô Tả Thuật Toán & Hướng Dẫn Vận Hành (Online CCPP)

Tài liệu này mô tả chi tiết nguyên lý hoạt động của từng thuật toán, từng cơ chế xử lý trong project [ROBOT](file:///c:/Users/quocb/source/repos/baopdq/ROBOT), cùng hướng dẫn vận hành cho từng trường hợp sử dụng thực tế.

---

## 1. Tổng quan bài toán & các chỉ số đánh giá

Robot điểm di chuyển trên bản đồ lưới 2D hữu hạn kích thước `40 × 40` gồm các ô vuông đồng nhất (viền ngoài là vật cản). Robot không có bản đồ toàn cục trước mà chỉ quan sát cục bộ trong bán kính $\rho$ (`sensor_radius`, mặc định `5`).

Mỗi ô trong bản đồ nội bộ (`known_map`) có 4 trạng thái ([ccpp/grid.py](file:///c:/Users/quocb/source/repos/baopdq/ROBOT/ccpp/grid.py)):
- `UNKNOWN (-1)`: Chưa được cảm biến quan sát.
- `FREE (0)`: Đã phát hiện là ô trống nhưng chưa đi qua phủ.
- `OBSTACLE (1)`: Vật cản hoặc biên bản đồ.
- `COVERED (2)`: Đã được robot đi qua phủ.

Các chỉ số đánh giá kết quả (`SimulationResult`):
- **Coverage %** (`coverage_percent`): Tỷ lệ số ô trống khả đạt đã được phủ (`covered_count / total_reachable`).
- **Path Length $L(P)$** (`path_length`): Tổng chiều dài đường đi (tính theo bước lưới 1 đơn vị cho di chuyển thường và khoảng cách Euclid cho các đoạn thẳng bất kỳ góc của Theta\*).
- **Turns $N_T(P)$** (`turns`): Tổng số lần đổi hướng chuyển động.
- **Backtracks** (`backtrackings`): Số lần robot rơi vào ngõ cụt và phải quay lui toàn cục.
- **Holes Verified** (`holes_detected`): Số hốc kín được phát hiện và ưu tiên phủ cục bộ (riêng cho ACM).

---

## 2. Nguyên lý hoạt động của từng thuật toán

### 2.1. Cảm biến cục bộ: LOS vs OFS ([ccpp/sensors.py](file:///c:/Users/quocb/source/repos/baopdq/ROBOT/ccpp/sensors.py))
- **LOS (Line-of-Sight — có che khuất):** Kiểm tra tia tầm nhìn (`has_line_of_sight`) từ vị trí robot đến các ô trong bán kính $\rho$. Nếu có ô vật cản nằm chắn giữa, các ô phía sau vật cản đó sẽ bị che khuất (`UNKNOWN`).
- **OFS (Occlusion-Free — không che khuất):** Mở khóa toàn bộ các ô nằm trong hình tròn bán kính $\rho$ ($\Delta r^2 + \Delta c^2 \le \rho^2$) bất kể vật cản xen giữa. Dùng để cô lập và đo tác động của hiện tượng che khuất cảm biến khi so sánh với **ACM-LOS**.

### 2.2. ACM-LOS & ACM-OFS — Adaptive Coverage Motion ([ccpp/acm.py](file:///c:/Users/quocb/source/repos/baopdq/ROBOT/ccpp/acm.py))
Thuật toán lõi gồm 3 giai đoạn phối hợp liên tục:

1. **Chọn & duy trì hướng phủ thích nghi (`_straight_coverage_length`):**
   - Đánh giá độ dài đường thẳng trống liên tiếp quan sát được $\ell_t(d)$ theo các hướng lân cận `FREE`.
   - Nếu hướng đi thẳng hiện tại `heading` còn ô trống ($\ell_t(F) > 0$), robot **ưu tiên giữ thẳng** để giảm số lần rẽ $N_T(P)$.
   - Khi phía trước bị chặn hoặc đã phủ, robot chọn hướng rẽ $a^* = \arg\max_{d \in A_t} \ell_t(d)$ có đường chạy thẳng dài nhất.

2. **Phát hiện hốc & phủ cục bộ ưu tiên (`detect_hole` trong [ccpp/hole_detection.py](file:///c:/Users/quocb/source/repos/baopdq/ROBOT/ccpp/hole_detection.py)):**
   - Kiểm tra 4 cấu hình cục bộ quanh robot (`(a)`–`(d)`):
     - `(a)`, `(b)`: Đang đi thẳng (`F` trống), bên Trái (`L`) hoặc Phải (`R`) là ô trống nhưng ô liền sau phía sau nó bị chặn (`OBSTACLE` hoặc `COVERED`).
     - `(c)`, `(d)`: Chuẩn bị rẽ Phải (hoặc Trái) do `F` bị chặn, nhưng phía ngược lại vẫn còn ô trống.
   - Từ ô hạt giống `seed`, bắn tia song song với `F` trong bán kính $\rho$ ($i^2 + 1 \le \rho^2$) để tìm ô chặn đầu tiên và dựng **cổng hốc $\Gamma_t$**.
   - Chạy **BFS cục bộ** từ $\Gamma_t$ (chặn không cho lan ngược sang hành lang chính): nếu toàn bộ biên hốc đều là `OBSTACLE`/`COVERED` và **không chạm ô `UNKNOWN`**, hốc được xác nhận là hốc kín hợp lệ.
   - Robot lập tức rẽ vào phủ sạch toàn bộ hốc bằng `_cover_hole_locally` (hạn chế rẽ tối đa) trước khi đi tiếp, tránh bỏ sót vùng lõm nhỏ khiến phải quay lui xa về sau.

3. **Quay lui toàn cục bằng Multi-target Theta\* ([ccpp/theta_star.py](file:///c:/Users/quocb/source/repos/baopdq/ROBOT/ccpp/theta_star.py)):**
   - Khi không còn ô `FREE` kề cạnh (`adj_free` rỗng), robot thu thập tập đích `_frontier_targets` (các ô `FREE` đã biết nằm cạnh vùng `COVERED`).
   - Chạy `multi_target_theta_star` tìm đường đi **bất kỳ góc (any-angle)** ngắn nhất qua các ô đã biết (`COVERED` hoặc `FREE`) tới ô đích gần nhất, giúp đường quay lui ngắn hơn đường Manhattan của A\* thông thường.

### 2.3. BA\* — Boustrophedon Motions + A\* ([ccpp/baselines.py](file:///c:/Users/quocb/source/repos/baopdq/ROBOT/ccpp/baselines.py))
- Thực hiện quét zic-zac (Boustrophedon) theo thứ tự ưu tiên hướng cố định: `NORTH -> SOUTH -> EAST -> WEST`.
- Không có cơ chế đánh giá $\ell_t(d)$ hay phát hiện hốc trước.
- Khi vào ngõ cụt, dùng `multi_target_astar` (A\* 4 hướng theo khoảng cách Manhattan) để quay lui về điểm biên gần nhất.

### 2.4. STC — Spanning Tree Coverage ([ccpp/baselines.py](file:///c:/Users/quocb/source/repos/baopdq/ROBOT/ccpp/baselines.py))
- Chia lưới thành các khối `2 × 2` (mega-cell) và ưu tiên đi vòng theo quy tắc bám phải (`Right -> Forward -> Left -> Back`) trong từng khối `2 × 2` trước khi sang khối chưa thăm.
- Với các bản đồ có hành lang rộng 1 ô hoặc hốc lẻ (như `E3`, `E4`, `G3`, `G4`), kết hợp `multi_target_astar` ở các điểm kẹt để đảm bảo phủ đủ **100%** các ô khả đạt.

---

## 3. Bộ bản đồ chuẩn ([ccpp/maps.py](file:///c:/Users/quocb/source/repos/baopdq/ROBOT/ccpp/maps.py))

Tất cả 24 bản đồ đều có kích thước `40 × 40` và được đảm bảo liên thông hoàn toàn từ điểm xuất phát `(2, 2)`:
- **`E1`**: Không gian mở rộng với vật cản thưa thớt.
- **`E2`**: Vật cản lõm dạng chữ `L`, chữ `T` và bậc thang.
- **`E3`**: Vật cản dạng chữ `U`/`C`, hành lang hẹp, ngõ cụt dễ tạo hốc.
- **`E4`**: Môi trường hỗn hợp (vùng mở + hành lang hẹp + nhiều buồng/hốc cục bộ).
- **`G1_1` – `G1_5`**: 5 bản đồ chuẩn nhóm mở/thưa.
- **`G2_1` – `G2_5`**: 5 bản đồ chuẩn nhóm vật cản lõm `L`/`T`/bậc thang.
- **`G3_1` – `G3_5`**: 5 bản đồ chuẩn nhóm chữ `U`/`C`, hành lang và ngõ cụt.
- **`G4_1` – `G4_5`**: 5 bản đồ chuẩn nhóm phức hợp độ khó cao.

---

## 4. Cách vận hành cho từng trường hợp

### Trường hợp 1: Mô phỏng trực quan từng bước trên Web UI
Phù hợp để quan sát cách robot khám phá bản đồ, phát hiện hốc (màu tím) và quay lui Theta\* (đường xanh dương).

1. Khởi chạy server tại thư mục `ROBOT`:
   ```powershell
   C:\Users\quocb\AppData\Local\Python\bin\python.exe server.py --port 8080
   ```
2. Mở trình duyệt tại `http://127.0.0.1:8080`.
3. Chọn **Environment Map** (ví dụ `E3` hoặc `E4`), chọn **Algorithm** (`ACM-LOS`, `ACM-OFS`, `BA*` hoặc `STC`), chỉnh **Sensor Radius ($\rho$)** và **Playback Speed**.
4. Nhấn **Run & Play** để chạy tự động, **Pause/Resume** để tạm dừng, hoặc **Step** để xem từng bước một.

**Ý nghĩa màu sắc trên Canvas:**
- Xám đậm: Ô chưa khám phá (`UNKNOWN`) | Đen: Vật cản (`OBSTACLE`) | Xám xanh: Trống đã thấy (`FREE`) | Trắng: Đã phủ (`COVERED`).
- Đường **Hồng**: Đường phủ thông thường | Đường **Tím**: Đang phủ hốc đã xác nhận (`Covering Verified Hole (BFS)`) | Đường **Xanh dương**: Đường quay lui toàn cục (`Theta*` / `A*`) | Chấm **Đỏ**: Vị trí & hướng robot.

### Trường hợp 2: Tự vẽ bản đồ vật cản để kiểm thử tình huống riêng
1. Trên Web UI, chọn một bản đồ nền bất kỳ rồi nhấn **Reset**.
2. Bật tùy chọn **Edit Obstacles on Grid (Click/Drag)**.
3. Click hoặc kéo chuột trên lưới để thêm/xóa vật cản (ví dụ tạo thử một hốc chữ `U` hẹp hoặc hành lang zic-zac).
4. Tắt checkbox chỉnh sửa nếu muốn và nhấn **Run & Play** — thuật toán sẽ chạy trực tiếp trên bản đồ bạn vừa vẽ.

### Trường hợp 3: So sánh hiệu năng các thuật toán (Benchmark)
- **Qua Web UI:** Nhấn nút **Benchmark E1–E4** hoặc **Benchmark G1–G4** trên thanh trên cùng để chạy cả 4 thuật toán (`ACM-LOS`, `ACM-OFS`, `BA*`, `STC`) với bán kính $\rho$ đang chọn và xem bảng so sánh trực tiếp.
- **Qua dòng lệnh (CLI):**
  ```powershell
  # Chạy bộ E1–E4
  C:\Users\quocb\AppData\Local\Python\bin\python.exe benchmark.py --suite E --radius 5

  # Chạy bộ 20 bản đồ G1–G4
  C:\Users\quocb\AppData\Local\Python\bin\python.exe benchmark.py --suite G --radius 5

  # Chạy toàn bộ 24 bản đồ
  C:\Users\quocb\AppData\Local\Python\bin\python.exe benchmark.py --suite all --radius 5
  ```

### Trường hợp 4: Khảo sát ảnh hưởng của che khuất (LOS vs OFS) & bán kính cảm biến $\rho$
- Thay đổi thanh trượt **Sensor Radius ($\rho$)** từ `3` đến `10` trên Web UI (hoặc cờ `--radius` ở CLI).
- Chạy cùng một bản đồ phức tạp (như `E3`, `E4`, `G3_*`) với `ACM-LOS` rồi đổi sang `ACM-OFS`:
  - Khi $\rho$ nhỏ hoặc nhiều tường chữ `U`/`C`, **ACM-LOS** bị che khuất nên ít phát hiện hốc sớm hơn hoặc cần nhiều bước khám phá hơn so với **ACM-OFS**.

### Trường hợp 5: Kiểm thử tự động & tích hợp vào script Python khác
- Chạy toàn bộ bộ unit tests:
  ```powershell
  C:\Users\quocb\AppData\Local\Python\bin\python.exe -m unittest discover -s tests -v
  ```
- Hoặc gọi trực tiếp trong Python:
  ```python
  from ccpp import ACMPlanner, BAStarPlanner, STCPlanner
  from ccpp.maps import get_map

  env = get_map("E3")
  res = ACMPlanner(sensor_mode="LOS", sensor_radius=5).run(env)
  print(res.summary_dict())
  ```
