# 两车 DDS 隔离与视频流适配操作记录

操作日期：2026-11-27 ~ 2026-11-28（按电脑的 Asia/Shanghai 时间）。
涉及车辆：一号车 HW-10CCA58E（STA `192.168.167.118`）、二号车 HW-A0857935（STA `192.168.167.136`），同一路由器 `zte-lab`。
本记录是两份「网络连接适配操作记录」的后续，专门记录**为适配电脑端多车协同而做的车端改动**；网络恢复模块、`wifi_conf.py`、NetworkManager 配置均未改动。

---

## 一、为什么要改车端

电脑端已经做到「每条 WebSocket 只发给指定 IP」，但现场仍然出现「选 2 号车却动 1 号车」、速度抖动、odom/scan 混数据、两路画面取不到帧。三组证据把根因指向车端：

1. **图重叠**：两台车各自 `/rosapi/nodes` 返回 63 / 64 个节点，其中 30 / 31 个节点名重复（两台车各跑一套同名节点）。`/controller/cmd_vel` 的发布者列表里，每台车的 `rosbridge_websocket`、`body_control`、`line_following` 都出现两次。
2. **投递率对照**：同一话题 `/controller/cmd_vel`，本车发 20 条 → 本车订阅收到 20/20；发到另一台车 → 对方订阅收到 8/20（B→A）、17/20（A→B）。**指令跨车投递是常态，不是偶发**。
3. **静默基线**：不操作时 6 秒内两车 `cmd_vel` 均为 0 条，抖动不是「别的节点在乱发」，而是两车命令流互相叠加。

结论：两台车共用一个默认 DDS 域（DOMAIN 0），rosbridge 把消息发布进共享图，另一台车的订阅者同样收得到；同名相机/图像节点也互相干扰，导致 `/image_raw` 发布异常。**客户端单播无法解决，必须在车端隔离 DDS。**

方案选择：`ROS_LOCALHOST_ONLY=1`（DDS 只在本机发现/通信，rosbridge 仍走 TCP 到电脑），而不是给两车分配不同 `ROS_DOMAIN_ID`。用户选定并要求「下次启动还生效」。

---

## 二、车内文件改动

启动链路：`start_node.service`（enabled，开机自启）→ `/home/pi/software/start_node.sh` → `docker exec -u ubuntu -w /home/ubuntu ClawPi /bin/zsh -c "source ~/.zshrc; ros2 launch bringup bringup.launch.py"`。容器 `ClawPi` 为 host 网络、无 entrypoint、ROS 未配环境变量，所以要在**两层**各写一次。

| 车辆 | 路径 | 改动 | 备份 |
|---|---|---|---|
| 一号车 .118 | `/home/pi/software/start_node.sh` 第 4 行 | `docker exec` 增加 `-e ROS_LOCALHOST_ONLY=1`（容器被重建也保留） | `start_node.sh.bak-20261127-194427` |
| 一号车 .118 | 容器内 `~/.zshrc` | 末尾追加 `export ROS_LOCALHOST_ONLY=1`（launch 会 source 它） | 同批备份 |
| 二号车 .136 | `/home/pi/software/start_node.sh` 第 4 行 | 同上 | `start_node.sh.bak-20261127-195453` |
| 二号车 .136 | 容器内 `~/.zshrc` | 同上 | 同批备份 |

写入方式：先备份再改，幂等；两车分别执行 `sudo -n systemctl restart start_node.service`；查 `/proc/*/environ` 确认运行时各 **33 个 ROS 进程**真的带 `ROS_LOCALHOST_ONLY=1`。

**没有改动**：`rosbridge` 配置、底盘/舵机程序、`usb_cam` 的 launch 参数、Nav2/AMCL 参数、网络恢复模块。没有发送运动命令，没有重启整车。

---

## 三、隔离验证（电脑侧经 rosbridge 测量）

| 指标 | 隔离前 | 隔离后 |
|---|---|---|
| `/rosapi/nodes` 节点数 | 63 / 64 | **33 / 33** |
| 重名节点 | 30 / 31 | **0 / 0** |
| 静默 6 秒 `cmd_vel` | A=0 / B=0（排除其它节点乱发） | A=0 / B=0 |
| 本车对照 | — | A→A 20/20、B→B 20/20 |
| **跨车投递** | A→B 17/20、B→A 8/20 | **A→B 0/20、B→A 0/20** |
| 顶栏 / 遥控页告警 | 红色「⚠ ROS 域共享」、首次遥控确认框 | 均不再触发 |

**画面一并恢复（同一根因）**：

| 指标 | 隔离前 | 隔离后 |
|---|---|---|
| `/image_raw` 发布者 | 无（`web_video_server` 返回 200 但 0 帧） | 有，rosbridge 订阅 3 s 得 12 / 5 帧 |
| HTTP MJPEG 3 s | 只有 multipart 头 | 5.2 MB / 68 帧（.118）、2.7 MB / 37 帧（.136） |
| 真实 `CameraStream` 4 s | — | 88 / 45 帧（22.6 / 11.8 fps，640×480，无报错） |
| 真实 App 双车同屏 | — | 22.1 / 4.9 fps，顶栏无红色告警 |

推断：共享域中两车同名相机/图像节点互相抢注与干扰，导致 raw 图像发布异常；隔离后各车只看到自己的图。

证据保存在电脑 `.work/`：`after_isolation.png`（真实 UI 双画面 + 无告警）、`real_frame_118.jpg` / `real_frame_136.jpg`、旧告警对照 `shared_domain.png`。

---

## 四、视频流帧率实验与回退（重要：最终状态是「全部回退」）

### 4.1 基线

两车共用 `/home/ubuntu/ros2_ws/src/peripherals/config/usb_cam_param.yaml`：
`framerate=30.0`、`640×480`、`pixel_format=yuyv`、`io_method=mmap`、`autoexposure=false`（固定曝光 100）；`v4l2-ctl --get-parm` 协商值也是 30.000 fps。

车端 `/image_raw` 实测：.118 ≈ **18 Hz**；.136 ≈ **3.8 Hz**（3.76–4.02，min 0.129 s / max 0.532 s / std 0.15 s，抖动极大）。`/image_raw/compressed` 约 22 Hz / 7 Hz。客户端与车端同量级、`web_video_server` 未限速 → **链路不丢帧，瓶颈在车端采集**。

排查发现：`usb_cam` 的 `autoexposure: false` 并没关掉传感器内部自动曝光，V4L2 仍为 `auto_exposure=3 (Aperture Priority)`、`exposure_time_absolute=313` 为 inactive；2 号车画面更暗（平均亮度 104.5 vs 1 号车 126.4），自动曝光拉长采集间隔。

### 4.2 曾经做过的固定曝光改动（已全部撤销）

在 `start_node.sh` 的 `ros2 launch` **之前**加过这五行（实测重启 service 后 V4L2 设置会保留，所以不需要延迟下发）：

```bash
v4l2-ctl --set-ctrl auto_exposure=1
v4l2-ctl --set-ctrl exposure_time_absolute=313
v4l2-ctl --set-ctrl brightness=40
v4l2-ctl --set-ctrl gamma=100
v4l2-ctl --set-ctrl backlight_compensation=0
```

| 车辆 | 结果 | 处置 |
|---|---|---|
| 一号车 .118 | 固定曝光后 18 Hz → **7.8–8.5 Hz**；手动模式扫曝光 50/100/200/313 最优也仅 12 Hz，均低于原值 | 用 `start_node.sh.bak-20261127-202811` 恢复脚本，显式把 V4L2 设回默认，重启后亮度 127.9 |
| 二号车 .136 | 8.3 Hz，但亮度偏低、偏青、噪点明显，画面几乎不可用 | 11-28 用 `start_node.sh.bak-20261127-202813`（保留 DDS 隔离、无相机改动）恢复脚本；回退前另存 `start_node.sh.bak-20261128-131000` |

### 4.3 二号车 11-28 的最终回退

- **脚本**：删掉上述五行，保留 `docker exec -e ROS_LOCALHOST_ONLY=1`。
- **V4L2 设备状态**（关键）：V4L2 控制是**设备持久状态**，只回退脚本不够，必须显式设回驱动默认值：

```bash
v4l2-ctl -d /dev/video0 --set-ctrl brightness=0
v4l2-ctl -d /dev/video0 --set-ctrl gamma=67
v4l2-ctl -d /dev/video0 --set-ctrl backlight_compensation=0
v4l2-ctl -d /dev/video0 --set-ctrl auto_exposure=3
v4l2-ctl -d /dev/video0 --set-ctrl exposure_time_absolute=313
```

（自动模式下某个控制会报 `Permission denied`，属正常；最终 `--get-ctrl` 校验五项全部为默认值。）

- **效果**：车端 `/image_raw` **12.2–13.1 Hz**（比固定曝光时更好），客户端 5 秒收 52 帧（约 10.4 fps）；画面 mean/std 从 115.5/34.3 变为 **144.1/58.1**，沙盘、斑马线、红绿灯、标志清晰，无过曝/欠曝/偏色。
- 旧帧 `.work/final_frame_136.jpg`、新帧 `.work/after_revert_136.jpg` 保存在电脑。
- **未重启 `start_node.service`**：V4L2 已即时生效，脚本改动下次启动生效；车端断电重启后驱动默认同样是 `auto_exposure=3`。

### 4.4 结论与后续方向

- 「拿画质换帧率」在 2 号车上不成立；两车当前都保持**自动曝光**。
- USB 带宽不是瓶颈：相机 `Bus 03 Port 1` 独占一个 480M 控制器，串口 `ch341` 在 Port 2 只占 12M；YUYV 640×480@30 约 18 MB/s，远未跑满。
- 更可疑的是 `load average` 2.6–4.06（4 核）与大量 `<defunct>` 僵尸进程（stop_ros 遗留）。
- 未执行的候选方向（需先确认）：① 查 CPU 占用并清理僵尸进程；② 给自动曝光设上限；③ `pixel_format` 改 mjpeg；④ 降分辨率（会让红绿灯只有十几像素，**不建议**）。

---

## 五、电脑端配合改动（简述，完整见设计说明）

- 程序侧新增共享域检测：连接后调 `/rosapi/nodes` 检测重名 → `state.shared_graph / duplicate_nodes`，顶栏红色「⚠ ROS 域共享」、遥控页红字、首次遥控前弹确认、日志给修复指引。隔离后这些告警不再触发，检测逻辑保留作兜底。
- 电脑端的多车会话、逐车指令路由、按车帧/订阅与画面墙，见 `docs/多车协同设计说明_20261128.md`。

---

## 六、备份与回滚

| 车辆 | 备份文件 | 含义 |
|---|---|---|
| 一号车 .118 | `start_node.sh.bak-20261127-194427` | DDS 隔离改动前 |
| 一号车 .118 | `start_node.sh.bak-20261127-202811` | 相机固定曝光回滚后的脚本 |
| 二号车 .136 | `start_node.sh.bak-20261127-195453` | DDS 隔离改动前 |
| 二号车 .136 | `start_node.sh.bak-20261127-202813` | **保留 DDS 隔离、没有相机改动**（现用版本的来源） |
| 二号车 .136 | `start_node.sh.bak-20261128-131000` | 11-28 相机回退前的脚本（含固定曝光五行） |

**只回滚相机参数**：把 `start_node.sh` 换成 `*.bak-20261127-202813`，再按 §4.3 显式下发五条 V4L2 默认控制。不要只换脚本。

**完全回滚 DDS 隔离**（会重新出现指令串车与画面异常，不建议）：用各自最早的备份恢复 `start_node.sh`，删掉容器内 `~/.zshrc` 末尾的 `export ROS_LOCALHOST_ONLY=1`，`sudo -n systemctl restart start_node.service`；然后按 §三 的方法重新测节点数与跨车投递率确认。

**重启范围**：只重启 `start_node.service`，不涉及 `wifi.service`；service 保持 `enabled + active`。`systemctl restart` 已演练等价「下次启动」，**整机断电冷启动未实测**，不能把服务重启等同于冷启动。

---

## 七、操作注意事项

- 车端 sshd 对多会话/高频连接会 10054 重置。使用电脑 `.work/plan_a_ssh.py`：单连接 + 单 PTY exec + base64 传脚本，**一条命令跑完整段脚本**，不要拆成多次 SSH。
- 所有 `v4l2-ctl` 与 `ros2 topic` 检查都在容器内需要 `source ~/.zshrc`；`ros2 topic hz` 曾因该 source 的输出干扰而误报「does not appear to be published yet」，改用 `echo --once` 才能确认。
- 两车的相机、USB 拓扑、`usb_cam_param.yaml` 完全一致，帧率差异来自个体/负载而非配置差异；不要用「把 1 号车参数抄到 2 号车」当修复手段。
- 本记录不含任何密码；SSH 主机密钥与凭据仍按两份网络连接适配记录里的说明保存在电脑。
