# Theo dõi cổ tay trái khi bị che khuất bằng hai Kinect v2

**Vũ Tâm, 15/12/2026.** Trên lượt kiểm chứng xoay chậm, phương án C cho tọa độ ở **345/347 cặp (99,42%)**. So với A, C có thêm 40 mẫu và mất 2 mẫu. Số khoảng gián đoạn giảm từ 18 xuống 2. Cần đo riêng độ chính xác tuyệt đối, độ trễ và tỷ lệ nhận đúng tay.

[Báo cáo 5 trang có ảnh đối chiếu](UR3_Bao_cao_tien_do_20261215.pdf) · [Số liệu A/B/C](data/ket_qua.csv) · [Các mốc truy vết](data/moc_doi_chieu.csv)

## Thay đổi đã chạy trên máy lab

- Khôi phục hai luồng Kinect ở 5.000 Mb/s. Ghi nhận giới hạn USBFS 16 MB khi gặp lỗi cấp phát và kiểm tra lại ở 128 MB. Lượt 110909 có 0 bản tin trên cả năm topic BACK dù recorder đã đăng ký. Từ đó kiểm tra bản tin thực tế của từng camera trước khi ghi và kiểm tra số bản tin sau khi ghi.
- Bổ sung chế độ ghi một người với lời nhắc tiếng Việt, 10 giây vào vị trí, 55 giây ghi, nhắc che FRONT ở giây 15 và quay lại ở giây 35. Ghi ảnh độ sâu, CameraInfo, PoseArray, landmarks JSON và overlay cho mỗi camera.
- Kiểm tra tờ giấy ABC 123 trên cả ảnh RGB gốc và ảnh đã căn theo depth. Cả hai góc đều bị lật ngang. Node 2D lật ảnh trước suy luận và trả hoành độ chuẩn hóa về lưới depth bằng `1 - x`. Tham số `input_mirrored` mặc định tắt tại node, bật cho cả hai camera trong `tools/fusion_ready/cameras.launch.py`. Đã build gói `ur3_pose_tracking_2d` và kiểm tra tĩnh bằng băng cổ tay trái.
- Các thử nghiệm cũ dùng ID 16 theo quan sát trước sửa. Bổ sung lựa chọn ID 15 cho phân tích sau sửa, giữ giá trị mặc định cũ để tái lập các lượt trước. Khi xoay người, nhãn hai bên có thể còn bất đồng.

## Phương pháp phát lại

Ghép một đối một trong 100 ms. Các mốc thời gian tính từ cặp ghép đầu tiên theo stamp FRONT. Với chuyển động riêng của BACK cần dùng stamp BACK. Chuyển tọa độ về `base_link` bằng ngoại tham hai camera ngày 01/12 và phép biến đổi FRONT sang đế ngày 12/12.

Khi hai nguồn hợp lệ, trọng số 2D của từng nguồn là `q = visibility × presence`. Điểm trung bình có trọng số là `(qF × pF + qB × pB) / (qF + qB)` nếu có đủ điểm tin cậy và tổng dương. Dùng vùng thân FRONT/BACK tối thiểu 0,46/0,36 theo trục y chuẩn hóa. Kiểm tra chuyển động riêng từng camera với ngưỡng 400 mm trong tối đa 300 ms và kiểm tra bất đồng hai nguồn ở 200 mm.

| Phương án | Quy tắc |
|---|---|
| A | Bước 31. Dùng BACK 15 làm tham chiếu trong hai bag sau sửa. Chọn FRONT 16 khi cả hai khoảng cách ghép chéo ≤ 200 mm và cả hai khoảng cách cùng nhãn > 200 mm. Nếu chưa đủ bằng chứng thì dùng FRONT 15 khi có. |
| B | Lọc vùng trước khi xác nhận. Bỏ FRONT khi mơ hồ. Khi thiếu điểm, cho phép giữ nhãn đã xác nhận tối đa 600 ms nếu mốc FRONT gần nhất cách tối đa 300 ms và ứng viên vượt qua kiểm tra tính liên tục cùng danh tính. |
| C | Thêm kiểm tra giữa các đầu ra hợp lệ, chặn bước trên 400 mm trong tối đa 300 ms. Mẫu thiếu không cập nhật mốc. Lớp này không loại thêm mẫu ở cả hai lượt. |

BACK 15 là giả định tham chiếu cho thí nghiệm, có đối chiếu bằng băng cổ tay tại các ảnh chọn lọc. Chưa gán nhãn thủ công mọi khung. Các thử nghiệm A/B/C chạy ngoại tuyến, chưa đưa vào node hợp nhất thời gian thực.

## Điều thu được từ dữ liệu

| Bag | Kết quả có giá trị |
|---|---|
| 103505 | Ghi thử, người thử chưa thực hiện động tác. Loại khỏi đánh giá. |
| 105117 | Tại 22,008 s, BACK nhảy 1.683,0 mm. Độ sâu trung vị 2,247 → 3,767 → 2,252 m, điểm 2D ở khung lỗi vẫn là 0,938. Ở 37,075 s, cùng ID 16 lệch 850,5 mm, ghép chéo chỉ lệch 98,4 và 15,8 mm. |
| 110909 | Loại do BACK trống. |
| 111907 | Trước sửa ảnh, tay giơ cao là tay phải và tay trái có băng đen. BACK có ID 16 ở 140/148 cặp thiếu FRONT. Trên cùng 299 bước, kiểm tra 3D giảm P90 từ 79,6 xuống 46,7 mm. Độ phủ giảm từ 352 xuống 322 trên 360 cặp. |
| 120521 | Phát triển sau sửa ảnh. BACK có tọa độ ở 125/125 cặp thiếu FRONT 15 trước lọc. Đoạn chỉ BACK dài nhất 18,922 s. Trên cùng 214 cặp có hai nguồn, ghép lại FRONT giảm trung vị lệch từ 1.048,7 xuống 54,2 mm, số cặp lệch trên 200 mm giảm từ 213 xuống 9. |
| 124301 | Kiểm chứng độc lập đầu tiên, xoay chậm. Ghi 54,22 s với 6.571 bản tin, đủ 10 topic. Có 361/362 bản tin khung xương FRONT/BACK và 347 cặp ghép. |

**Sự kiện 41,152–41,305 s của bag 120521.** Khi BACK thiếu tọa độ, A chọn FRONT 15 thay cho FRONT 16. Khi BACK trở lại, vị trí nhảy sang cổ tay kia. B và C giữ FRONT 16 và giảm bước từ 1.091,7 xuống 33,4 mm trên cùng hai mốc. Tắt riêng ghi nhớ trong B làm số mẫu có tọa độ giảm từ 347 xuống 339 ở bag 120521. Trên bag 124301 cả hai cấu hình đều cho 345 mẫu.

| Bag | Độ phủ A → C | Gián đoạn A → C | Số bước chung | P90 chung A → C (mm) | Max chung A → C (mm) |
|---|---:|---:|---:|---:|---:|
| 120521 | 341 → 347 / 351 | 5 → 2 | 330 | 17,5 → 17,2 | 1.091,7 → 175,9 |
| 124301 | 307 → 345 / 347 | 18 → 2 | 284 | 29,3 → 27,5 | 169,9 → 182,9 |

Độ phủ là tỷ lệ cặp có tọa độ. Bước dịch chuyển tính bằng khoảng cách Euclid giữa hai đầu ra liền kề đủ tọa độ, cách tối đa 300 ms. So sánh chung chỉ lấy các bước tồn tại trong cả A, B, C. Trong CSV, dấu chấm là dấu thập phân. Ô trống là chưa báo cáo hoặc không đủ mẫu.

**Giới hạn của lượt 124301.** P90 của toàn bộ 342 bước C là 30,3 mm, cao hơn mục tiêu thử 0,3 mm. Tại 16,971 và 35,618 s, BACK thiếu ID 15 3D, FRONT thiếu xác nhận gần. C đánh dấu thiếu. Không coi bước 259,2 mm của A tại 16,971–17,128 s là đã giảm về 0. Khoảng 16,695–17,128 s có độ dịch chuyển 372,8 mm trong 433 ms và được tính riêng. Từ 35,259 đến 35,402 s, C dịch 182,9 mm, riêng BACK 15 dịch 169,9 mm trong 133,6 ms. Ước tính chiều dài khuỷu–cổ tay thay đổi mạnh, cần đối chiếu tiếp.

## Tái lập trên máy lab

Chạy từ gốc workspace có ROS 2 Jazzy, gói ROS đã build và dữ liệu cục bộ. Mỗi thư mục bag phải có metadata.yaml và MCAP. Chạy lại sẽ ghi lại các bảng 32, 33 và ảnh 33 trong thư mục cha của từng bag.

```bash
(
  set -e
  cd ~/ur3_hri_dev_ws
  source /opt/ros/jazzy/setup.bash
  source install/setup.bash
  d=docs/experiments/20261215/scripts
  root="$HOME/ur3_experiment_data/bao_cao_20261215"
  for bag in \
    "$root/sau_sua_id15_120520/20_che_khuat_co_do_tin_cay_20261215_120521" \
    "$root/34_luot1_cham_124300/20_che_khuat_co_do_tin_cay_20261215_124301"
  do
    python3 "$d/UR3_buoc32_kiem_tra_co_tay.py" --bag "$bag"
    python3 "$d/UR3_buoc33_dinh_va_mau_thieu.py" --bag "$bag"
  done
)
```

Các script chẩn đoán 29–31 cũng nhận `--bag`. Giữ các script cùng thư mục để sử dụng các hàm chung. Hai script chụp RGB và overlay cần hai camera đang hoạt động. Lệnh kiểm tra dưới đây dùng NumPy và dữ liệu giả lập, không cần camera.

```bash
(
  set -e
  export PYTHONPATH="src/ur3_human_fusion:src/ur3_pose_tracking_2d:src/ur3_pose_tracking_3d:${PYTHONPATH:-}"
  python3 docs/experiments/20261215/checks/check_mirror.py
  python3 docs/experiments/20261215/checks/check_wrist.py
)
```

Tệp `data/ma_nguon.sha256` lưu dấu kiểm tra của 7 tệp chỉnh sửa tại phiên 15/12, tính từ gốc repo. Số liệu tóm tắt được chép từ đầu ra Terminal. Các bag thô ở trên máy lab.

## Bắt đầu lại ở lượt 2

1. Giữ nguyên hai camera và ngưỡng. Kiểm tra hai luồng thực sự có bản tin và xác nhận dấu băng tay trái. Ghi lượt 2 xoay tự nhiên tại vị trí cũ, sau đó lượt 3 ở vị trí khác. Hai lượt này chưa thực hiện ở cuối phiên 15/12.
2. Đối chiếu nhãn bằng ảnh và kiểm tra các bước lớn, khoảng trống, số mẫu có thêm hoặc mất đi. Rà lại các đoạn phát hiện sai độ sâu và biến thiên chiều dài cẳng tay.
3. Kiểm chứng sai số tuyệt đối, độ trễ và trạng thái thiếu dữ liệu trước khi cân nhắc tích hợp thời gian thực cho UR3.
