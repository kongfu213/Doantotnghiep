# Đo sai số CHỈ TRONG LÚC CHẠY ĐƯỜNG HÀN

## Cơ chế

SolderTask vẫn thực thi đúng best.transfer và best.descent đã chọn. Không tách goal,
không lập kế hoạch lại, không thay đổi bộ trọng số hay tham số thời gian.

`best.descent` vốn chứa cả đoạn xuống và đường hàn. Bộ đo dùng FK trên quỹ đạo
đã chọn để xác định waypoint tiếp xúc đầu tiên, rồi dùng
`feedback.desired.time_from_start` của controller làm cửa sổ thời gian lấy mẫu.
Chỉ lấy mẫu từ đầu đường hàn đến cuối đường hàn. Không lấy đoạn chuyển, đi xuống,
thời gian dwell hoặc rút mỏ. Ranh giới tiếp xúc có dung sai số học 0,1 mm khi tìm
waypoint đầu, không phải bộ lọc loại các mẫu phản hồi có sai số lớn.

Dữ liệu đo lấy từ `feedback.actual.positions` của FollowJointTrajectory.
Đây là trạng thái phản hồi của controller, KHÔNG lấy cấu hình khớp kế hoạch để
thay cho trạng thái đo. FK tính TCP kẹp rồi nhân hand_to_tip đã xác định lúc gắp.
Dùng `feedback.desired.positions` chỉ để tính thêm sai số actual–desired.

Đường tham chiếu nằm trong frame world, trùng RobotModel của dự án.
- Linh kiện hộp: khoảng cách 3D đến đoạn thẳng hữu hạn giữa hai điểm đường hàn.
- Linh kiện trụ: khoảng cách 3D đến đường tròn giải tích (bao gồm lệch khỏi mặt
  phẳng), không lấy khoảng cách đến đa giác 48 cạnh.
- Giữ các độ dịch 2 mm đang có trong code hàn. Đo đúng đường đang yêu cầu thực hiện,
  không so với mép linh kiện chưa dịch.

Các UUID goal cũ và mẫu trước lúc arm được bỏ qua. Chỉ nhận phản hồi của tay hàn,
đủ các khớp và đúng goal. Mẫu không hữu hạn, thiếu khớp, trùng hoặc đảo thời gian
không được dùng để tạo sai số bằng 0.

## Build và chạy

Áp dụng patch tại thư mục gốc workspace (đọc hướng dẫn ngoài ZIP), rồi:

```bash
cd ~/2tay_ws
colcon build --packages-select ur_onrobot_mtc --symlink-install
source install/setup.bash
```

Giữ các bước khởi động fake controllers + move_group đang dùng. Thay lệnh mở
nhiệm vụ hàn bằng:

```bash
ros2 launch ur_onrobot_mtc pcb_solder.launch.py execute:=true \
  measure_weld_error:=true weld_error_output_dir:="$HOME/solder_tracking"
```

Trong terminal khác:

```bash
source ~/2tay_ws/install/setup.bash
ros2 run ur_onrobot_mtc robot_cli
```

Nhập `solder 1`, `solder 2`, `solder 3` hoặc `solder all` như trước.
Nếu đang có node PCB/task server cũ thì dừng nó trước khi mở node mới.
Có thể tắt bộ đo bằng `measure_weld_error:=false`.

## Kết quả

Mỗi pad/đường tròn tạo một cặp file riêng:
- `weld_<timestamp>_c1_p1.csv`: từng mẫu thực thi.
- `weld_<timestamp>_c1_p1_summary.csv`: bảng tổng hợp cho slide/đồ án.
- Pad 1/2 đánh số từ 1; pad 0 là đường tròn của linh kiện trụ.

Các cột mẫu:
- `time_from_start_s`: thời gian controller trong goal chứa xuống + hàn.
- `weld_elapsed_s`: thời gian tính từ đầu đoạn hàn.
- `actual_x/y/z_m`: vị trí đầu mỏ tính từ khớp phản hồi.
- `desired_x/y/z_m`: vị trí đầu mỏ tính từ khớp mong muốn ở chính mẫu feedback đó.
- `nearest_x/y/z_m`: điểm gần nhất trên đường chuẩn.
- `geometric_error_mm`: khoảng cách actual tới đường chuẩn, đơn vị mm.
- `tracking_error_mm`: khoảng cách actual–desired đầu mỏ ở cùng feedback, đơn vị mm.

Cột tổng hợp:
- `rmse_mm`, `max_error_mm`: RMSE và sai số lớn nhất đối với đường chuẩn.
- `tracking_rmse_mm`, `tracking_max_mm`: sai số actual–desired của đầu mỏ.
- `start_error_mm`, `end_error_mm`: khoảng cách mẫu đo đầu/cuối tới đầu/cuối đường.
- `execution_success`: kết quả MoveIt thực thi goal.
- `data_valid`: dữ liệu có đủ điều kiện lấy mẫu hay không, KHÔNG phải kết luận độ
  chính xác đạt yêu cầu hàn. Chưa tự đặt ngưỡng sai số đạt/không đạt.
- `samples`, `time_coverage`, `max_gap_s`, `rejected`, `overflow`, `goal_id`: kiểm tra dữ liệu.

Mặc định chỉ đánh dấu data_valid=1 khi execution thành công, ít nhất 2 mẫu,
phủ ít nhất 80% thời lượng đoạn hàn, mọi khoảng trống kể cả hai biên không quá
0,1 s, không có mẫu không hợp lệ và không tràn bộ nhớ đệm. Đây là ngưỡng kiểm tra
lấy mẫu, không phải ngưỡng sai số chấp nhận của mối hàn. RMSE tính đều theo các mẫu
nhận được, chưa phải tích phân theo thời gian.

Nếu không có mẫu: RMSE/MAX được ghi nan và data_valid=0. Thực thi bị lỗi sẽ xuất
kết quả có execution_success=0, data_valid=0, không trộn vào kết quả hoàn tất.

## Vẽ đồ thị

Cài matplotlib nếu chưa có (ví dụ `sudo apt install python3-matplotlib`).
Sau khi có CSV thật:

```bash
python3 ~/2tay_ws/src/moveit2_tutorials_ur_onrobot/ur_onrobot_mtc/scripts/plot_weld_error.py \
  --directory "$HOME/solder_tracking"
```

Script chỉ vẽ dữ liệu data_valid=1 và execution_success=1, bỏ qua bản ghi thiếu.
Đồ thị PNG gồm sai số hình học và sai số actual–desired theo thời gian đường hàn.

## Nếu không nhận được dữ liệu

Kiểm tra hidden action topic:

```bash
ros2 topic list --include-hidden-topics
ros2 topic hz /right_joint_trajectory_controller/follow_joint_trajectory/_action/feedback
```

Nếu tay trái hàn thì kiểm tra topic left. Tên mặc định theo controllers.yaml của
repo. Nếu đã đổi namespace/controller, dùng launch argument khi mở node, ví dụ:

```bash
ros2 launch ur_onrobot_mtc pcb_solder.launch.py execute:=true \
  weld_error_right_feedback_topic:=/YOUR_CONTROLLER/follow_joint_trajectory/_action/feedback
```

Subscription tạo lúc node khởi động. Không dùng ros2 param set để đổi topic giữa
lúc chạy vì thao tác đó không nối lại subscription.

Các tham số chất lượng `solder.error.min_time_coverage` và
`solder.error.max_feedback_gap_seconds` được đọc lại khi bắt đầu từng đường hàn.
Nếu data_valid=0 do tần số thấp thì cần xem tần số feedback và thời lượng hàn;
không tự nới ngưỡng rồi coi đó là bằng chứng đã đạt chất lượng đo.

## Phạm vi kết luận

Đây là sai số đầu mỏ trong mô hình mô phỏng/controller phản hồi. Fake hardware có
thể trả actual gần bằng desired, nên sai số nhỏ không chứng minh độ chính xác robot
thật hoặc chất lượng mối hàn. Sai số hình học nhỏ riêng lẻ không chứng minh đi hết
đường (đặc biệt đường tròn); xem thêm tracking_error, cửa sổ lấy mẫu và video.
Đoạn này chưa đánh giá sai số hướng hoặc biến dạng/nhiệt.

## Kiểm tra đã thực hiện

Đã build và chạy unit test C++17 cho khoảng cách đoạn thẳng, đường tròn trong 3D,
RMSE, điểm bắt đầu của đường tròn kín và cửa sổ loại xuống/dwell/rút. Đã kiểm tra
cú pháp hai launch Python và script vẽ. Môi trường tạo patch không có ROS 2/MoveIt,
nên chưa build toàn package hay chạy robot mô phỏng. Cần chạy build và kiểm thử
thực thi trên máy ROS của bạn trước khi đưa số liệu vào đồ án.

Nguồn API: control_msgs/FollowJointTrajectory.action (ros-controls/control_msgs),
https://github.com/ros-controls/control_msgs/blob/humble/control_msgs/action/FollowJointTrajectory.action
và cấu hình controller có sẵn trong repository.
