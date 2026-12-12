# UR3 — Ghi chú thực nghiệm 12/12/2026

## Thiết lập và phép đổi hệ

Hai Kinect cố định. Kinect trước từng báo LIBUSB_ERROR_NO_MEM khi mở đồng thời hai camera. Tăng usbfs_memory_mb từ 16 lên 128 MB và khởi động lại riêng camera trước, sau đó xác nhận cả bốn luồng ảnh. Trên mô hình UR3 đang chạy, TF base → base_link có tịnh tiến bằng 0 và quay 180° quanh Z. Tư thế UR3 trong RViz dùng joint_state_publisher_gui.

Chuỗi tọa độ: với BACK áp dụng pair_measured_20261201.json để đổi về hệ Kinect trước. Sau đó đổi dấu X, dùng hiệu chuẩn Kinect trước → base từ P1–P6, rồi đổi dấu X và Y để sang base_link. RMSE fit 7,01 mm. Sai lệch kiểm tra P8–P10 lần lượt 4,61 / 11,55 / 48,62 mm. Mốc tĩnh trong buổi này lệch 41,7 mm giữa hai camera (90/102 mẫu depth hợp lệ), chủ yếu theo Z (36,4 mm).

## Kết quả cổ tay

Trong cấu hình thực nghiệm đã đối chiếu với người thử, ID 15 là cổ tay phải và ID 16 là cổ tay trái. Các phép phân tích ghép mẫu một đối một theo dấu thời gian trong 100 ms.

| Lượt thử | Kết quả |
|---|---|
| base_link_one_person_static_20261212_110337 | 28,76 giây, 193/197 bản tin FRONT/BACK, 184 cặp ghép, 161 cặp ID 16 hợp lệ. Khoảng cách trung vị 249,2 mm, P90 319,7 mm. |
| 04_kiem_tra_co_tay_depth_20261212_113353 | 69 cặp ghép, cả hai cổ tay đều hợp lệ 69/69. Chênh thời gian trung vị 37,5 ms. ID 15 trung vị 65,9 mm, P90 70,8 mm. ID 16 trung vị 57,4 mm, P90 65,1 mm. |
| 05_che_khuat_co_tay_trai_20261212_114655 | 29,22 giây, 195/197 bản tin khung xương FRONT/BACK, 188 cặp ghép. Đoạn 8–20 giây, FRONT có 10/76 và FRONT ưu tiên + BACK bù có 76/76. BACK bù 66/66 cặp FRONT mất ID 16. |

Bag 05: 0–8 giây có 52/52 cặp với cả hai phương án. Đoạn 20–30 giây, FRONT có 23/60 và quy tắc bù có 60/60. Ảnh ở khoảng 24 giây vẫn thể hiện FRONT chưa bắt lại ID 16. Tỷ lệ này tính trên các cặp đã ghép và đo khả năng duy trì tọa độ trong thử nghiệm ngoại tuyến. Chưa đo độ nhảy khi chuyển nguồn hoặc độ chính xác theo vị trí thật.

## Ảnh dùng để báo cáo

- RViz cùng hệ base_link: image(20261212-040134).webp.
- Bag 04: 04_co_tay_front_scaled.webp và 04_co_tay_back_scaled.webp, vòng vàng ở ID 16. Overlay 384 × 318, depth 512 × 424. Bản FRONT chưa đổi tỷ lệ có vòng vàng sai vị trí.
- Bag 05: 05_overlay_che_khuat.webp, ưu tiên hàng 11 và 17 giây.
- Bag và các file phân tích trên máy lab: ~/ur3_experiment_data/bao_cao_20261212. Bag đứng yên đầu tiên nằm trực tiếp trong ~/ur3_experiment_data.

## Phép thử tiếp theo

Đo dịch chuyển 3D giữa hai điểm liên tiếp trong đầu ra ngoại tuyến của bag 05, tách FRONT → BACK, BACK → FRONT và giữ cùng nguồn. Dùng cùng phép hiệu chuẩn, ghép 100 ms và lọc khoảng giữa hai điểm trên 300 ms. Báo số lần, trung vị, P90 và cực đại. Chuyển động thật của tay cũng góp vào các khoảng dịch chuyển này.

## Kết quả chuyển nguồn đã đo

Bag 05 có 188 cặp ghép. FRONT → BACK có một bước 491,49 mm trong 171,1 ms, lúc người thử xoay để che cổ tay trái. BACK → FRONT có một bước 48,23 mm trong 151,6 ms. Chưa xác nhận được một khoảng hồi phục ổn định ở cuối bag.

Bag 04 cho phép giả lập đổi nguồn trên cùng dữ liệu. Trong 67 khoảng hợp lệ cho mỗi chiều, trung vị dịch chuyển FRONT → BACK là 57,3 mm (P90 66,2), so với 5,9 mm khi giữ FRONT. BACK → FRONT là 57,9 mm (P90 65,2), so với 5,6 mm khi giữ BACK. Trung vị mức tăng theo từng cặp lần lượt 50,6 và 52,3 mm. Cả 67/67 trường hợp mỗi chiều cho bước dịch chuyển lớn hơn khi đổi nguồn. Đây là các thời điểm trong một bản ghi, cần lặp ở tư thế và vị trí khác để đánh giá khả năng tổng quát.

Các ảnh trong thư mục figures là ảnh thực nghiệm. Tệp data/ket_qua_tong_hop.csv ghi lại các số tổng hợp từ log. Rosbag gốc ngày 12/12 và CSV chi tiết do các script sinh ra nằm trên máy lab. Phiên tiếp theo sẽ so chuyển trực tiếp với chuyển có làm mượt, đo đồng thời độ nhảy và độ trễ.

## Dùng lại dữ liệu

- Bảng `data/bag_index.csv` ghi tên và vị trí các bag trên máy lab.
- JSON `data/camera_front_to_ur_base_20261212.json` ghi ma trận và quy ước xử lý điểm dùng trong phiên. Bước đảo X là phản xạ trên tọa độ điểm.
- Từ thư mục gốc workspace đã source ROS 2 Jazzy và overlay, chạy `python3 docs/experiments/20261212/scripts/UR3_do_do_nhay_bag05.py` để tái tạo hai tệp độ nhảy bag 05 trên máy chứa bag.
- Script `scripts/UR3_so_sanh_chuyen_nguon_bag04.py` tái tạo phép giả lập đổi nguồn ở nhiều thời điểm.
