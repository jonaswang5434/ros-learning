# ESP32 micro-ROS Int32 发布/订阅示例

本项目基于 ESP-IDF 和 micro-ROS，在 ESP32-S3 上通过 Wi-Fi 与 ROS 2 通信：

- ESP32 每秒向 `/int32_publisher` 发布一个递增的 `std_msgs/msg/Int32`，串口打印 `Sent: 0`、`Sent: 1`……
- ESP32 订阅 `/int32_subscriber`。收到 ROS 2 消息后，串口打印 `Received: <数字>`。

## 环境要求

- ESP-IDF 5.5（本项目已用 ESP-IDF 5.5.5 构建验证）
- ESP32-S3
- ROS 2 Jazzy，以及与其匹配的 micro-ROS Agent
- ESP-IDF Component Manager（构建时从 ESP Component Registry 获取 micro-ROS 组件 `24.x`）

## 参考文档
https://developer.espressif.com/blog/2026/11/introducing-micro-ros-component/?utm_source=chatgpt.com

## 配置 Wi-Fi 和 Agent

在项目目录启用 ESP-IDF 环境，并设置目标芯片：

```bash
. "$IDF_PATH/export.sh"
idf.py set-target esp32s3
idf.py menuconfig
```

在 `menuconfig` 中配置：

1. `micro-ROS Settings` 下选择 WLAN 网络接口。
2. 设置 Wi-Fi SSID 和密码。
3. 将 `micro-ROS Agent IP` 设为运行 Agent 的电脑在该 Wi-Fi 局域网内的 IPv4 地址。
4. 将 `micro-ROS Agent Port` 设为 `8888`。

开发板和 Agent 主机需要处于可互通的网络中，并允许 UDP 8888。`sdkconfig` 含本机网络配置，已加入 `.gitignore`；不要把 Wi-Fi 密码提交到仓库。

## 构建、烧录和运行

先在 ROS 2 主机启动 Agent。以下以 Jazzy 为例：

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

也可以使用 Docker：

```bash
docker run -it --rm --net=host \
  microros/micro-ros-agent:jazzy udp4 --port 8888
```

Agent 启动后，在 ESP-IDF 终端构建、烧录并查看串口输出：

```bash
idf.py build
idf.py -p PORT flash monitor
```

将 `PORT` 替换为开发板串口，例如 `/dev/ttyUSB0`。成功连接后，串口应每秒输出递增的 `Sent:` 数字。

## ROS 2 话题测试

在另一个终端加载 ROS 2 环境（以下仍以 Jazzy 为例）：

```bash
source /opt/ros/jazzy/setup.bash
ros2 node list
ros2 topic list
```

查看 ESP32 发布的计数器：

```bash
ros2 topic echo /int32_publisher
```

向 ESP32 发布一个整数，板端串口应打印 `Received: 42`：

```bash
ros2 topic pub --once /int32_subscriber std_msgs/msg/Int32 "{data: 42}"
```

## Git 提交说明

- `dependencies.lock` 应提交，用于锁定 ESP-IDF 组件依赖版本。
- `build/`、`managed_components/`、`sdkconfig` 和 `.vscode/` 属于生成文件或本机配置，已忽略。
- 本机的 `components/micro_ros_espidf_component/` 是旧的本地组件副本；项目现从 ESP Component Registry 获取 micro-ROS 组件，不需要将该副本提交。
