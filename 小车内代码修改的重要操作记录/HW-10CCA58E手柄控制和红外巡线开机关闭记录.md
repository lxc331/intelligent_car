# 1 号车：手柄控制和红外巡线默认关闭

2026-12-28 11:53（车端 UTC+8），仅 HW-10CCA58E，ClawPi 容器。此前 11:35 已单独停止这两个进程。本次修改启动配置，取代此前临时停用记录中“重启恢复”的说明。没有重启车端服务或整车，没有发运动指令。

## 车内文件改动

开机路径：`start_node.service` → `/home/pi/software/start_node.sh` → `ClawPi` 内 `ros2 launch bringup bringup.launch.py`。当前 `need_compile=False`，子启动文件按源码路径加载。

| 容器内文件 | 变更 |
| --- | --- |
| `/home/ubuntu/ros2_ws/src/app/launch/start_app.launch.py` | `enable_line_infrared_following` 默认为 `false`，不加载红外巡线子启动文件。保留视觉巡线、雷达、目标跟踪。 |
| `/home/ubuntu/ros2_ws/src/peripherals/launch/joystick_control.launch.py` | `enable_joystick_control` 默认为 `false`，只禁用手柄控制进程，保留 `joy_node` 输入节点。 |

两个文件权限仍为 `0755 ubuntu:ubuntu`。未修改安装目录、系统服务、总启动文件、网络或电脑端 App。后续如重建容器、覆盖源码或改用安装目录启动，需要重新确认开关。

## 备份和恢复

- 车端宿主机：`/home/pi/docker/tmp/carapp-backup-20261228-1145/original/`，容器内映射为 `/home/ubuntu/shared/carapp-backup-20261228-1145/original/`。
- 电脑端：`.work/boot-HW-10CCA58E-20261228-1145/original/`。两端同级的 `staged/` 是本次部署版本。
- 临时恢复：在车辆停稳、结束任务后，下一次启动总入口时按需传入 `enable_joystick_control:=true` 或 `enable_line_infrared_following:=true`。不要重复启动已运行的 bringup。
- 完全回滚：先核对目标车和文件是否有后续改动；如无，在容器内以 ubuntu 用户从 original 目录把需要恢复的文件按同名复制回上表对应位置，保留 0755 权限。确认车辆处于安全状态后，下次正常开机生效。

## 验证

原件和部署文件均比对过两端 SHA-256。用车载 ROS 解析实际总入口及子启动配置，不执行节点：默认和显式全关时只排除两项目标；分别开启时只恢复所选项；全开时与原列表一致。复查两个进程均不在运行，视觉巡线、joy_node、视频和导航仍在。未进行断电重启测试。
