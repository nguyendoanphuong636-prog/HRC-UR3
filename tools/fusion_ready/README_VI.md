# Chuẩn bị fusion Kinect trước/sau

Chuẩn bị dựa trên nhánh tam/dual-kinect-perception, commit afa14b2.
Các tệp mới độc lập, không thay mã cũ. Chưa chạy ROS 2/Kinect thật trên máy tác giả.
Không có sẵn hiệu chuẩn thật; CSV trống phải được điền bằng phép đo.

## Tối nay — không cần camera

Giải nén để thư mục này nằm tại ~/ur3_hri_dev_ws/tools/fusion_ready.
Trong Terminal thường (không dùng env -i vì launch camera OpenGL/RViz cần giao diện):

```bash
cd ~/ur3_hri_dev_ws
bash tools/fusion_ready/preflight.sh
```

Đọc toàn bộ kết quả. IMPORTS OK xác nhận Python đó import được các module;
chưa xác nhận MediaPipe tạo model thành công, GPU/USB hoạt động hoặc camera chạy.
Chọn đường dẫn Python có IMPORTS OK, và model tồn tại/không rỗng.
Nếu không có Python phù hợp, xử lý môi trường tối nay trước khi launch.
Không cần build lại toàn workspace chỉ để chạy các script này.

Kiểm thử toán học (Python cần numpy):

```bash
python3 tools/fusion_ready/test_offline.py
```

## Chuẩn bị vật dụng

- Hai Kinect v2 cùng nguồn/adapter USB 3, giá chắc, dây không căng.
- Nhãn front/back gắn trên camera và ghi serial thật; mặc định launch lấy từ mã cũ,
  chưa xác minh đó là đúng hai thiết bị ngày mai.
- Vật chuẩn cứng, mờ, điểm đánh dấu dễ nhận biết; thước và giá giữ vật.
- Các vị trí dùng tính hiệu chuẩn và vị trí kiểm tra được đánh dấu riêng.
- Không di chuyển hai camera sau khi thu điểm. Nếu di chuyển, đo lại hiệu chuẩn.

Hai camera phải cùng nhìn được các điểm vật lý dùng để ghép cặp.
Hai điểm trên hai mặt đối diện của bảng KHÔNG tự động là cùng điểm 3D;
nếu dùng bảng hai mặt cần biết chính xác quan hệ hình học/độ dày.
Nếu hai góc nhìn không có vùng chung hoặc không xác định được cùng điểm,
dừng cách đo cặp này và dùng bảng chuẩn/cách đo với hệ tham chiếu chung.
Không dùng các khớp người do MediaPipe ước lượng làm điểm chuẩn.

## Ngày mai — Terminal A: hai camera và pose

Dừng demo_human và các driver/pose cũ trước; chỉ chạy một bộ pipeline.
Mỗi Terminal ROS nạp:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ur3_hri_dev_ws/install/setup.bash
cd ~/ur3_hri_dev_ws
```

Launch sau dùng workspace hiện tại. Nếu Python/model nằm ở workspace cũ,
thêm pose_python:=/duong/dan/python và model:=/duong/dan/model.task từ preflight.
Nếu serial khác, thêm front_serial:=SERIAL_THAT back_serial:=SERIAL_THAT.

```bash
ros2 launch "$PWD/tools/fusion_ready/cameras.launch.py"
```

Nếu loader báo thiếu libfreenect2, dùng đúng đường dẫn cài sẵn thực tế;
không tự thay LD_LIBRARY_PATH bằng đường dẫn phỏng đoán.

Terminal B kiểm tra:

```bash
ros2 topic info /kinect_front/human_skeleton_depth
ros2 topic info /kinect_back/human_skeleton_depth
ros2 topic echo /kinect_front/human_skeleton_depth --once
ros2 topic echo /kinect_back/human_skeleton_depth --once
```

Frame phải đúng kinect_front_depth_optical_frame và kinect_back_depth_optical_frame.
Nếu topic/frame khác, cần sửa cấu hình có kiểm chứng trước khi chạy transform.

## Thu điểm hiệu chuẩn giữa camera — chưa cần UR3

Sao chép pair_points_template.csv thành pair_points_measured.csv, không sửa bản mẫu.
Mẫu có 7 điểm fit, 3 điểm check độc lập. Các tọa độ đều tính bằng mét.
Điểm phân bố khắp vùng chung, nhiều độ cao/độ sâu, không thẳng hàng.
Ở từng điểm cố định, lấy XYZ từ mỗi camera của CÙNG điểm vật lý.
Không dùng cùng số pixel u/v cho hai camera: mỗi ảnh có tọa độ điểm riêng.
Dùng ảnh registered 512x424, không dùng ảnh RGB gốc 1920x1080.
Chọn vùng phẳng quanh điểm, ROI không cắt mép vật. Với điểm nằm trên bảng,
giữ bảng cố định trong cả hai lượt đo.

Công cụ đã có trong repository (thay U,V bằng pixel thật của từng ảnh):

```bash
python3 tools/front_kinect_phase5_measurement/depth_center_check.py --prefix /kinect_front --seconds 6 --u U --v V --radius 2
python3 tools/front_kinect_phase5_measurement/depth_center_check.py --prefix /kinect_back --seconds 6 --u U --v V --radius 2
```

U,V là ký hiệu, không dán nguyên vào Terminal. Copy Approximate ROI XYZ vào CSV.
Công cụ này dùng median ROI và intrinsics; chất lượng còn phụ thuộc chọn pixel,
độ phẳng, Depth và cách xác định điểm. Đây là phép đo sơ bộ, không bảo đảm độ chính xác.

Giải back -> front:

```bash
python3 tools/fusion_ready/pair_calibration.py tools/fusion_ready/pair_points_measured.csv --out tools/fusion_ready/pair_measured.json
```

Xem fit RMSE và lỗi từng điểm check; giữ kết quả dù không tốt để báo cáo trung thực.
Không có ngưỡng chính xác/an toàn được chứng nhận. Kiểm tra lỗi độc lập so với
độ chính xác cần cho thí nghiệm và sai số dụng cụ; nếu lớn, xem lại điểm và đo lại.
JSON được tạo không có nghĩa hiệu chuẩn đạt. Không dùng tệp cũ nếu lần giải mới thất bại.

## Terminal C: transform + fusion + marker

Chỉ chạy với JSON đã đo và kiểm tra. Không tạo JSON identity để giả hiệu chuẩn.

```bash
ros2 launch "$PWD/tools/fusion_ready/pair_fusion.launch.py" calibration:="$PWD/tools/fusion_ready/pair_measured.json"
```

Topics riêng: /fusion_demo/front, /fusion_demo/back, /fusion_demo/fused,
/fusion_demo/status, /fusion_demo/markers. Frame chung là camera TRƯỚC,
không phải base_link. Visualizer cũ chỉ chấp nhận base_link nên không dùng cho nhánh này.

## Terminal D: RViz và kiểm tra

```bash
rviz2
```

Fixed Frame: kinect_front_depth_optical_frame.
Add MarkerArray: /fusion_demo/markers. Các trục optical có thể khác cảm nhận
trên/dưới trong RViz; điều chỉnh góc nhìn, không đổi nhãn frame để làm hình đẹp.

```bash
ros2 topic echo /fusion_demo/status --once --full-length
ros2 topic echo /fusion_demo/fused --once
```

## Ghi dữ liệu cho báo cáo

Tạo thư mục phiên đo ngoài repository, ví dụ ~/ur3_experiment_data.
Chạy rosbag sau khi các topic xuất hiện, kết thúc bằng Ctrl+C:

```bash
mkdir -p ~/ur3_experiment_data
ros2 bag record -o "$HOME/ur3_experiment_data/pair_$(date +%Y%m%d_%H%M%S)" /kinect_front/human_skeleton_depth /kinect_back/human_skeleton_depth /fusion_demo/front /fusion_demo/back /fusion_demo/fused /fusion_demo/status
```

Ghi riêng: hai camera thấy người, che cổ tay phía trước, che phía sau,
mất cả hai nguồn và phục hồi. Một người trong vùng quan sát; chưa xử lý nhiều người.
Thử che vật lý không bảo đảm MediaPipe báo NaN: ghi trạng thái thực tế thay vì suy đoán.

Lưu CSV điểm, JSON hiệu chuẩn, log, RViz và bảng kết quả vào Git sau khi review.
Không git add toàn bộ dữ liệu bag lớn. Cuối buổi commit rồi push personal HEAD
và origin HEAD như quy trình đã dùng.

## Các giới hạn phải ghi trong báo cáo

- Thử nghiệm vị trí khớp trong hệ camera trước, chưa liên kết UR3/base_link.
- Cần xác nhận đúng người/đúng phía trái phải ở hai góc nhìn, đặc biệt nhìn từ sau.
- Hai Kinect dùng timestamp host, chưa đồng bộ phần cứng.
- Node fusion hiện có lặp đầu ra theo timer 20 Hz và dùng timestamp xuất bản;
  20 Hz không phải 20 quan sát mới/giây. Dùng raw input stamp và bản ghi đầu vào
  để đánh giá tuổi dữ liệu/độ lệch thời gian, không đo latency từ stamp output.
- Node từ chối ghép khi lệch timestamp quá mức; nguồn chậm có thể gây nhiều mẫu
  NO_INPUT. Ghi lại số liệu trước khi điều chỉnh tham số, không nới ngưỡng tùy tiện.
- Chưa đánh giá tránh va chạm hoặc điều khiển robot thật.
