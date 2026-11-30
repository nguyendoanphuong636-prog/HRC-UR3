# Kiểm tra fusion hai nguồn skeleton giả lập — 30/11/2026

## Phạm vi
Chưa kết nối Kinect hoặc robot thật.
Kiểm tra luồng demo_human → fusion → visualizer → RViz.

## Kết quả
- Nguồn trước: 8 khớp hợp lệ, cổ tay trái được đặt NaN.
- Nguồn sau: 9 khớp hợp lệ.
- Fusion: FILL_FROM_BACK, đầu ra đủ 9 khớp với tọa độ hữu hạn.
- Frame đầu ra: base_link.
- frame_ok_front, frame_ok_back và stamp_skew_ok đều True.
- Khi dừng demo: STALE_OR_UNSYNCED, NO_INPUT, fused=0;
  cả 9 khớp đầu ra có tọa độ NaN.
- Khi chạy lại demo: FILL_FROM_BACK, fused=9.
- RViz hiển thị skeleton, MarkerArray báo Status: Ok.
- Chưa xác nhận trực quan việc skeleton biến mất trong khoảng mất nguồn.

## Môi trường
Sau khi cập nhật Fast DDS lên 2.14.7 và hai gói
rmw-fastrtps-cpp, rmw-fastrtps-shared-cpp lên 8.4.5,
lệnh liệt kê topic không còn lỗi khởi tạo node trong các lần kiểm tra.

## Cấu hình hiển thị
config/dual_kinect_fusion_demo.rviz

## Giới hạn
Chưa kiểm chứng dữ liệu Kinect thật, hiệu chuẩn camera,
độ trễ thực tế hoặc khả năng tránh va chạm của UR3.
