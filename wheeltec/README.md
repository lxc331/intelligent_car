# WHEELTEC 旧车后端与 Web 控制台

本目录负责大屏 3、4 号车的定位、路线规划、循迹、遥控与信号灯联动。保留当前路网 dc2be242 和两版兼容路网。仅包含两条优化候选路线，不含历史实车采集日志和厂商驱动。

## 离线使用

从 wheeltec 目录用 Python 3.12 运行，无需连接车辆。

```bash
python3 -B console/wheeltec_web_console_v01/run_server.py --plan-only --port 8780
```

浏览器访问 http://127.0.0.1:8780/ 。可预览路网和轨迹。GET /api/v1/map 获取地图，GET /api/fleet 获取车辆列表，GET /api/fleet/poses 获取定位状态。离线状态没有实时位姿。统一大屏的服务地址由团队单独配置。

运行离线测试用 `python3 -B robot/wheeltec_sandbox_trial_20261223/test_sandbox_trial.py`。

## 现场配置

|车贴及配置后缀|大屏|车辆 ID|ROS Domain|SSH 别名|
|---|---|---|---|---|
|1|3|wheeltec-01|2|wheeltec-lab-2|
|2|4|wheeltec-02|1|wheeltec-lab-1|

按车贴核对身份。旧协议内部编号与大屏显示号不同，保留原绑定。Jetson 需预装 ROS 2 Humble、底盘与雷达驱动、定位组件及 PyYAML。相机桥接另需 OpenCV。

1. 创建 .local 目录，将 config/site.example.json 复制为 .local/site.json。各项使用字符串。SN 为板卡序列号，IP 为现场地址，HOST 为 SSH HostKeyAlias。OVERLAY、BASE、LIDAR 分别为车端部署目录名和两个驱动构建目录名。TOOLS1、LOC1 对应车贴 1 的定位参数上级两层目录。具体层级见 robot 下的 start_cruise.sh。
2. 将已核验的 SSH 配置放入 .local/wheeltec-lab.ssh_config，使用上述别名和 wheeltec-lab-jump，指定本机私钥和已核验的 known_hosts 绝对路径，保持严格主机校验。
3. 运行 `python3 prepare_site.py` 生成 .local/runtime 私有副本。已有副本时先自行移走旧目录。后续现场操作从该副本进入。禁止提交 .local 或将私有副本复制回公开目录。
4. 现场人员确认供电、车辆身份和场地条件后，可用 `python3 -B robot/wheeltec_sandbox_trial_20261223/connect_car.py 1 --check` 核查车贴 1，车贴 2 替换数字。此命令需要 SSH。实车运动另行安排。
