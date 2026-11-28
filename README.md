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

### UART 启动与接收

默认通过 UART0 连接 micro-ROS Agent，TX 为 GPIO43，RX 为 GPIO44，波特率为 `921600`。首次握手的等待时间从 8 秒缩短为 **5 秒**，从硬件初始化完成、micro-ROS 任务启动时开始计时。UART 模式正常开机时关闭 Wi-Fi，避免联网和配网日志在握手期间写入 UART0。

接收回调会先读取缓冲区。缓冲区为空且调用方允许等待时，固件只阻塞等待首字节，随后立即取走已经到达的数据。此前，5 毫秒的等待在项目的 100 Hz FreeRTOS 配置下会被截断为 0，导致任务反复轮询。现在正等待时间向上取整，5 毫秒对应 1 个 tick（10 毫秒）。调用方指定超时为 0 时仍立即返回。

### BOOT 按键与配网（无主控时使用 Wi-Fi UDP）

**如果您已有主控，请跳过本节。** ESP32 默认使用 micro-ROS UART，通过串口与主控通信，无需给 ESP32 配网。

如果您没有主控，希望通过 Wi-Fi UDP 连接 micro-ROS Agent，可在固件运行时长按 BOOT 开启配网热点。按键操作如下。

| 操作 | 效果 |
| --- | --- |
| 短按 50 毫秒至 1.2 秒后松开 | 在 UART 与 Wi-Fi UDP 之间切换，保存新模式并重启。 |
| 长按至少 3 秒后松开 | 清除已保存的 Wi-Fi 凭据并重启，开启配网热点和网页。若使用 UART，下次正常重启时 Wi-Fi 会再次关闭。 |

配网页可设置通信模式、Agent 地址和底盘模式。UDP 模式通过 Wi-Fi 连接 Agent，默认地址为 `192.168.31.214:8888`。

### Agent 与 ROS 域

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
