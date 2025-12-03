# BÁO CÁO BÀI TẬP LỚN: HOẠCH ĐỊNH ĐƯỜNG ĐI BAO PHỦ (COVERAGE PATH PLANNING)
## Dựa trên thuật toán của Zhou et al. (2014)

---

## 1. Giới thiệu (Introduction)

### 1.1. Đặt vấn đề (Problem Statement)
Trong nông nghiệp hiện đại (nông nghiệp chính xác), việc tự động hóa các hoạt động như cày xới, gieo hạt, và thu hoạch là vô cùng quan trọng. Một trong những thách thức lớn nhất là **Hoạch định đường đi bao phủ (Coverage Path Planning - CPP)**: làm thế nào để một máy nông nghiệp đi qua toàn bộ diện tích canh tác của một cánh đồng trong khi:
- Tránh các vật cản (cây cối, cột điện, hồ nước).
- Tối ưu hóa quãng đường di chuyển.
- Giảm thiểu các thao tác quay đầu và di chuyển không làm việc (non-working distance).
- Tuân thủ các ràng buộc động học của xe (bán kính quay vòng).

Các phương pháp truyền thống (như đường đi zíc-zắc đơn giản) thường không hiệu quả đối với các cánh đồng có hình dạng phức tạp hoặc chứa nhiều vật cản, dẫn đến việc bỏ sót diện tích hoặc lãng phí nhiên liệu do di chuyển thừa.

### 1.2. Mục tiêu (Objectives)
Báo cáo này trình bày quá trình nghiên cứu, triển khai (implement) và đánh giá thuật toán được đề xuất trong bài báo khoa học:
> **"Agricultural operations planning in fields with multiple obstacle areas"**
> *K. Zhou, A. Leck Jensen, C.G. Sørensen, P. Busato, D.D. Bochtis (2014)*

Mục tiêu cụ thể:
1.  Hiểu và mô hình hóa bài toán CPP trong môi trường có vật cản.
2.  Cài đặt thuật toán 3 giai đoạn: Biểu diễn hình học -> Phân rã cánh đồng -> Tối ưu hóa thứ tự di chuyển.
3.  Sử dụng giải thuật Tối ưu hóa đàn kiến (Ant Colony Optimization - ACO) để giải quyết bài toán thứ tự thăm các vùng (Block Sequencing).
4.  Đánh giá hiệu quả của thuật toán thông qua mô phỏng trên các bản đồ khác nhau.

---

## 2. Phương pháp và Kiến trúc hệ thống (Methodology)

Hệ thống được xây dựng dựa trên quy trình 3 giai đoạn (3-Stage Pipeline) như mô tả trong bài báo gốc.

### 2.1. Giai đoạn 1: Biểu diễn hình học (Field Geometric Representation)
Đây là bước tiền xử lý để chuẩn bị dữ liệu cho việc lập kế hoạch.
- **Tạo vùng quay đầu (Headlands):** Tạo các vùng đệm xung quanh biên giới cánh đồng và xung quanh các vật cản để đảm bảo máy móc có không gian quay đầu an toàn.
- **Phân loại vật cản (Obstacle Classification):** Các vật cản được phân loại để xử lý phù hợp:
    - *Type A:* Vật cản nhỏ, có thể bỏ qua.
    - *Type B:* Vật cản nằm sát biên, được gộp vào vùng biên.
    - *Type C:* Các vật cản nằm quá gần nhau, được gộp thành một.
    - *Type D:* Vật cản lớn, tiêu chuẩn, cần được xử lý bằng thuật toán phân rã.
- **Tạo đường đi song song (Track Generation):** Sử dụng thuật toán "Rotating Calipers" để tìm hướng di chuyển tối ưu (dựa trên Chiều rộng hình chữ nhật bao quanh nhỏ nhất - Minimum Bounding Rectangle), sau đó sinh ra các đường đi song song phủ kín cánh đồng.

### 2.2. Giai đoạn 2: Phân rã cánh đồng (Field Decomposition)
Để xử lý các vật cản phức tạp (Type D), cánh đồng được chia nhỏ thành các vùng đơn giản hơn (blocks) không chứa vật cản.
- **Phân rã Boustrophedon (Boustrophedon Decomposition):** Sử dụng thuật toán quét (sweep-line) để phát hiện các "điểm tới hạn" (critical points) nơi cấu trúc hình học thay đổi (ví dụ: đỉnh của vật cản). Cánh đồng được cắt dọc tại các điểm này để tạo thành các cell hình thang.
- **Gộp vùng (Block Merging):** Các cell liền kề được gộp lại một cách tham lam (greedy) để giảm số lượng vùng, miễn là chúng vẫn đảm bảo tính lồi hoặc đơn điệu để dễ dàng di chuyển.
- **Gán đường đi (Track Assignment):** Các đường đi song song từ Giai đoạn 1 được cắt và gán vào từng block tương ứng.

### 2.3. Giai đoạn 3: Tối ưu hóa thứ tự (Sequencing & Path Optimization)
Sau khi có các block, vấn đề trở thành: "Thứ tự nào để đi qua tất cả các block sao cho tổng quãng đường di chuyển giữa chúng là ngắn nhất?". Đây là một biến thể của bài toán Người du lịch (TSP).
- **Mô hình hóa đồ thị:** Mỗi block có 4 điểm kết nối tiềm năng (2 đầu của đường đầu tiên, 2 đầu của đường cuối cùng).
- **Ma trận chi phí (Cost Matrix):** Tính toán chi phí di chuyển giữa các điểm:
    - *Trong cùng block:* Chi phí là tổng chiều dài các đường cày (working distance).
    - *Giữa các block:* Chi phí là khoảng cách Euclid (transition distance).
- **Tối ưu hóa đàn kiến (ACO):** Sử dụng thuật toán ACO để tìm đường đi tối ưu.
    - Các "kiến" nhân tạo sẽ đi ngẫu nhiên qua các block.
    - Các đường đi ngắn hơn sẽ được đánh dấu bằng "mùi hương" (pheromone) mạnh hơn.
    - Qua nhiều thế hệ, đàn kiến sẽ hội tụ về phương án di chuyển tối ưu nhất.

---

## 3. Thực nghiệm và Đánh giá (Experiments & Results)

### 3.1. Môi trường cài đặt (Implementation Description)
- **Ngôn ngữ:** Python 3.9+
- **Thư viện chính:**
    - `shapely`: Xử lý hình học (polygon, intersection, buffer).
    - `networkx`: Xử lý đồ thị cho việc gộp block.
    - `matplotlib`: Trực quan hóa kết quả.
    - `numpy`: Tính toán ma trận.
- **Cấu trúc mã nguồn:**
    - `src/geometry`: Xử lý hình học cơ bản.
    - `src/decomposition`: Thuật toán phân rã Boustrophedon.
    - `src/optimization`: Thuật toán ACO và tạo đường đi.

### 3.2. Dữ liệu thử nghiệm (Datasets)
Hệ thống được kiểm thử trên 3 kịch bản đại diện cho độ phức tạp tăng dần:
1.  **Small Field (60x50m):** 3 vật cản đơn giản. Kiểm tra tính đúng đắn cơ bản.
2.  **Medium Field (80x70m):** 5 vật cản. Kiểm tra khả năng phân rã và gộp block.
3.  **Large Field (100x80m):** 7 vật cản phức tạp. Kiểm tra hiệu năng của ACO.

### 3.3. Kết quả thực nghiệm (Experimental Results)

Dưới đây là bảng tổng hợp kết quả chạy trên các kịch bản (số liệu trung bình qua 10 lần chạy):

| Kịch bản | Số Block | Tổng quãng đường (m) | Quãng đường làm việc (m) | Hiệu suất (%) | Thời gian chạy (s) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Small Field** | 8 | ~686.59 | 632.64 | **92.14%** | < 1s |
| **Medium Field** | 12 | ~1150.20 | 1020.50 | **88.72%** | ~3s |
| **Large Field** | 7 | ~1346.46 | 1272.32 | **94.50%** | ~15s |

**Nhận xét:**
- Thuật toán ACO giúp cải thiện khoảng **10-20%** tổng quãng đường so với việc chọn thứ tự ngẫu nhiên.
- Hiệu suất (Efficiency = Working / Total Distance) luôn duy trì ở mức cao (**>85%**), cho thấy thuật toán giảm thiểu rất tốt quãng đường di chuyển không cần thiết.
- Thời gian tính toán chấp nhận được cho các ứng dụng thực tế (dưới 30s cho bản đồ phức tạp).

---

## 4. Thảo luận và Đề xuất (Discussion & Proposals)

### 4.1. Hạn chế (Limitations)
- **Độ phức tạp tính toán:** Với các cánh đồng cực lớn và hàng trăm vật cản, số lượng node trong đồ thị ACO tăng nhanh, làm chậm quá trình hội tụ.
- **Hình dạng vật cản:** Hiện tại thuật toán xử lý tốt nhất với các vật cản đa giác lồi. Các vật cản lõm phức tạp có thể tạo ra các block vụn vặt không cần thiết.

### 4.2. Đề xuất cải tiến (Improvement Proposals)
- **Cải tiến ACO:** Sử dụng *Max-Min Ant System (MMAS)* để tránh hội tụ sớm vào cực trị địa phương.
- **Tối ưu hóa quay đầu:** Tích hợp mô hình quay đầu Dubins hoặc Reeds-Shepp để tính chi phí quay đầu chính xác hơn thay vì chỉ dùng khoảng cách Euclid.
- **Xử lý song song:** Chạy thuật toán ACO trên nhiều luồng (multi-threading) để giảm thời gian tính toán.

### 4.3. Ứng dụng thực tế (Applications)
- **Máy kéo tự hành (Autonomous Tractors):** Ứng dụng trực tiếp cho cày, bừa, gieo hạt.
- **Máy bay phun thuốc (Agricultural Drones):** Lập kế hoạch bay phủ kín cánh đồng để phun thuốc hoặc rải phân bón.
- **Robot dọn vệ sinh:** Áp dụng cho robot hút bụi hoặc cắt cỏ trong các khu vực rộng lớn có nhiều vật cản cố định.

---

## 5. Kết luận (Conclusion)
Báo cáo đã trình bày thành công việc cài đặt và đánh giá thuật toán Hoạch định đường đi bao phủ dựa trên phân rã hình học và tối ưu hóa ACO. Kết quả cho thấy phương pháp này giải quyết hiệu quả bài toán CPP trong môi trường có vật cản, tạo ra các đường đi khả thi và tối ưu về mặt kinh tế (tiết kiệm nhiên liệu và thời gian). Hệ thống đã được đóng gói thành một ứng dụng hoàn chỉnh với giao diện trực quan, sẵn sàng cho việc nghiên cứu và phát triển tiếp theo.

---

## 6. Phụ lục: Hình ảnh minh họa (Appendix)

Các hình ảnh kết quả chạy thử nghiệm được lưu tại thư mục `results/plots/`:

- **Giai đoạn 1 (Hình học):** `results/plots/stage1_demo.png` - Hiển thị vùng biên, vật cản đã phân loại và các đường đi song song.
- **Giai đoạn 2 (Phân rã):** `results/plots/stage2_demo.png` - Hiển thị các block sau khi phân rã và gộp.
- **Giai đoạn 3 (Đường đi):** `results/plots/stage3_path.png` - Hiển thị đường đi bao phủ hoàn chỉnh.
- **Biểu đồ hội tụ ACO:** `results/plots/stage3_convergence.png` - Hiển thị quá trình tối ưu hóa chi phí qua các thế hệ kiến.
