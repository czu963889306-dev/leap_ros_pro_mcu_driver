# leap_ros_pro_mcu_driver

Leap ROS PRO 的 ESP32-S3 下位机固件，提供四轮底盘、机械臂舵机、里程计、IMU、STL26 雷达、电池监测、手柄控制和 Wi-Fi 配置。

## 主要功能

- 支持四轮麦克纳姆轮和四轮差速模式，可在配网页选择并保存。
- 支持 micro-ROS UART 和 Wi-Fi UDP，默认 UART；提供 `/cmd_vel`、`/servo_cmd`、`/servo_angles_cmd`、`/servo_angles`、`/odom`、`/imu`、`/scan`、`/arm_pose`、`/battery_state` 和 PID 参数服务。
- STL26 连接 UART1、RX GPIO41，波特率 230400。雷达按 360 个方向保存最近的有效回波，不再按每圈 500 个原始点截断；10 cm 及以内的回波被过滤。
- 雷达角度按 `(180 - 原始角度 + 360) % 360` 映射，恢复原有约 180° 前方可见范围：`0°～89°` 和 `269°～359°`；`90°～268°` 被屏蔽。ROS `LaserScan` 声明的最小量程为 0.10 m。
- 与 micro-ROS Agent 每 5 秒同步时间，失败后每秒重试；最近成功校准的时间最多保留 30 秒，时钟回拨时暂停带时间戳的发布以防时间戳倒退。
- 支持五路舵机、I²C 手柄接管、电池电压采集和 Wi-Fi 配网页。

## 通信与配置

micro-ROS UART 使用 UART0、GPIO43 TX、GPIO44 RX，波特率为 921600。硬件初始化完成、micro-ROS 任务启动后等待 5 秒，再开始串口握手。UART 模式平时关闭 Wi-Fi。

需要配网时，在固件运行中长按 BOOT 至少 3 秒，松开后主控会清除已保存的 Wi-Fi 凭据并重启，开启配网热点和网页。UART 模式下，下次正常重启会关闭热点。短按 BOOT 会保存新的通信模式并重启。UDP 模式通过 Wi-Fi 连接 Agent，默认地址为 `192.168.31.214:8888`。运行模式、Agent 地址和底盘模式可在配网页配置并保存。

ESP32 每秒检查一次当前 XRCE 会话，连续三次无响应后释放并重新创建节点、话题和服务。上位机更换 ROS 域时，在 Agent 启动脚本中从当前 `ROS_DOMAIN_ID` 取值。例如 UDP 模式可以这样启动：

```bash
export XRCE_DOMAIN_ID_OVERRIDE="${ROS_DOMAIN_ID:-0}"
exec ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

UART 模式沿用现有的串口启动命令，在它前面执行同一行 `export`。固件使用保留值 255，需要支持域覆盖的 Agent。若由 systemd 或 Docker 启动，请让服务或容器与上位机 ROS 2 应用读取同一份持久化的 `ROS_DOMAIN_ID` 配置，例如 `42`。[Agent 域配置说明](https://micro-xrce-dds.docs.eprosima.com/en/stable/agent.html#domain-id)

硬件引脚、雷达串口、底盘参数与同步周期分别位于 `main/config/board_config.h`、`network_config.h`、`motion_config.h` 和 `ros_config.h`。完整话题、机械臂接口及底盘运动学见 [协议说明](doc/protocols.md)。

## 构建与验证

已有旧版 micro-ROS 构建缓存的工程，请先按[协议说明](doc/protocols.md#published-topics)中的步骤更新接口并重编静态库。首次构建时加载 ESP-IDF 环境后执行：

```bash
idf.py build
```

当前 CMake 项目名为 `leap_ros_four`，应用固件为 `build/leap_ros_four.bin`，完整烧录包为 `build/merged-binary.bin`，完整包的烧录地址为 `0x0`。

无需硬件的主机测试：

```bash
bash tests/run_lidar_360_test.sh
bash tests/run_time_sync_tests.sh
```

上板后应验证雷达可见范围和近距离回波、运动与舵机控制、两种通信模式及时间同步。
