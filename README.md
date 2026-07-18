# Restaurant Service Robot Navigation Simulator

Dự án này là một ứng dụng mô phỏng điều hướng cho robot phục vụ nhà hàng (service robot) bằng Python. Mục tiêu của hệ thống là minh họa cách một hoặc nhiều robot có thể hoạt động trong môi trường nhà hàng thực tế, nhận yêu cầu phục vụ tại các bàn, tự động tìm đường đi đến mục tiêu, di chuyển an toàn và tương tác với môi trường có vật cản tĩnh cũng như người đi bộ.

## Mục đích chính

Dự án tập trung vào ba khía cạnh chính:

- Mô phỏng hành vi của robot phục vụ trong môi trường nhà hàng.
- Thực hiện lập kế hoạch đường đi bằng các thuật toán như A*, DWA và Hybrid Planner.
- Trực quan hóa quá trình điều hướng, theo dõi vị trí robot và phản ứng với môi trường động thông qua giao diện Tkinter + Matplotlib.

## Hệ thống hoạt động như thế nào

Ứng dụng bao gồm một môi trường mô phỏng nhà hàng với:

- Các bàn và khu vực phục vụ được biểu diễn rõ ràng trên bản đồ.
- Các vật cản tĩnh như tường, khu vực cấm hoặc thiết bị nội thất.
- Người đi bộ được mô phỏng như vật cản động để kiểm tra khả năng tránh va chạm.
- Hai robot có thể nhận nhiệm vụ phục vụ, di chuyển đến bàn được yêu cầu, thực hiện hành trình theo waypoint và quay về vị trí nghỉ hoặc vị trí đỗ sau khi hoàn thành nhiệm vụ.

Khi chạy chương trình, mỗi robot có thể:

1. Nhận yêu cầu phục vụ từ một bàn trong hệ thống.
2. Tìm đường đi đến bàn đó bằng thuật toán lập kế hoạch.
3. Dùng chiến lược điều khiển cục bộ để di chuyển an toàn và tránh va chạm.
4. Thực hiện hành trình theo chuỗi waypoint do người dùng thiết lập trong giao diện.
5. Quay về vị trí gốc hoặc vị trí đỗ sau khi hoàn thành nhiệm vụ.

Ngoài ra, hệ thống còn hỗ trợ chế độ Auto Mode, trong đó chương trình tự động sinh ra các yêu cầu phục vụ từ các bàn ngẫu nhiên và điều phối robot để thực hiện nhiệm vụ một cách liên tục.

## Các thuật toán được tích hợp

- A* cho việc tìm đường đi toàn cục.
- Dynamic Window Approach (DWA) cho điều khiển cục bộ và tránh vật cản.
- Hybrid Planner kết hợp A* và DWA để tạo luồng điều hướng gần với thực tế hơn.

## Tính năng nổi bật

- Mô phỏng hai robot phục vụ hoạt động đồng thời trong cùng một môi trường.
- Hỗ trợ hàng đợi yêu cầu phục vụ từ các bàn khác nhau.
- Hỗ trợ chế độ Auto Mode để tự động tạo yêu cầu bàn và điều phối robot phục vụ.
- Cho phép tạo và chạy chuỗi waypoint trong giao diện để điều khiển robot theo lộ trình tùy chỉnh.
- Mô phỏng cảm biến LiDAR để phát hiện vật cản gần robot.
- Cho phép thay đổi chế độ điều hướng giữa DWA, A* và Hybrid.
- Cung cấp giao diện đồ họa trực quan để quan sát vị trí robot, đường đi, hành trình và môi trường mô phỏng.

## Cấu trúc dự án

```text
Final_PJ/
├── main.py
├── GUI.py
├── Robot.py
├── Lidar.py
├── Obstacles.py
├── Person.py
├── Astar_planner.py
├── Pure_Astar_planner.py
├── DWA_planner.py
└── Hybrid_planner.py
```

## Công nghệ và công cụ sử dụng

- Python
- NumPy
- Matplotlib
- Tkinter

## Cách chạy

Từ thư mục dự án, chạy lệnh:

```bash
python main.py
```

## Giao diện và demo

### Giao diện chính

![Giao diện chính của robot phục vụ](images/gui.png)

### Mô phỏng điều hướng

![Mô phỏng robot di chuyển và tránh vật cản](images/obstacle.png)

### Mô phỏng phục vụ bàn chế độ automode

![Robot phục vụ di chuyển đến bàn](images/service.png)

### Chế độ chạy waypoints

![Robot phục vụ di chuyển các waypoint](images/waypoints.png)



## Ý nghĩa của dự án

Đây là một dự án học thuật và mô phỏng nhằm minh họa cách xây dựng một hệ thống điều hướng cho robot phục vụ trong môi trường thực tế. Nó phù hợp để nghiên cứu các khái niệm về:

- Path planning
- Obstacle avoidance
- Local/global navigation
- Robot simulation
- Human-aware environment modeling

## Tác giả

Nguyen Thien Nhan