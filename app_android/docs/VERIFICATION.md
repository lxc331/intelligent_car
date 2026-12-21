# CarPilot 四车版验收记录

- 日期：2026-12-22（Asia/Shanghai）
- 工程：`ClawPi智能小车/app_android`
- 范围：四车选择／切换安全、每车地址迁移与隔离、原生 JVM 单测、debug APK 构建、MuMu 模拟器界面与双模拟小车／模拟模型的端到端验证。
- 不在范围：真实 1–4 号车、真实 DeepSeek／通义千问 API、自动巡航等车端业务、真实网络环境下失联停车保证、真机多分辨率和竖屏、release 签名。

## 1. 工具链与设备

| 项 | 本次使用 |
| --- | --- |
| OS | Windows，项目路径含中文 |
| JDK | `C:\Users\AAA\AndroidToolchain\jdk-17.0.21.1+2` |
| Android SDK | compileSdk / targetSdk 36；minSdk 26 |
| Gradle | Wrapper 9.1.0，Android Gradle Plugin 9.x（以 `gradle/libs.versions.toml` 为准） |
| 模拟器 | MuMu Android 15，1600×900，ADB `127.0.0.1:16416` |
| ADB | `C:\Users\AAA\AppData\Local\Android\Sdk\platform-tools\adb.exe` |
| Python mock | 3.12；websockets 17.4、Pillow 12.3.0；纯标准库 HTTP |

中文项目路径曾使 Gradle 测试 worker 的 classpath 乱码并报 `ClassNotFoundException`。最终用 `scripts/build-debug.ps1` 自动选择临时 ASCII 盘符映射解决并清理映射；源码、产物仍位于真实 `ClawPi智能小车/app_android` 下。本次所有构建测试都用脚本入口 `powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\build-debug.ps1` 完成。

## 2. 单元测试

测试文件：

- `app/src/test/kotlin/com/carpilot/android/core/ControlCoreTest.kt`（13）
- `app/src/test/kotlin/com/carpilot/android/core/VehicleGarageTest.kt`（4）

最终 XML 汇总：

```text
TEST-com.carpilot.android.core.ControlCoreTest.xml: tests=13 failures=0 errors=0 skipped=0
TEST-com.carpilot.android.core.VehicleGarageTest.xml: tests=4 failures=0 errors=0 skipped=0
TOTAL tests=17 failures=0 errors=0 skipped=0
```

单车型核心覆盖：

- 组合方向键映射、相反按键抵消、零向量判断、三档线性速度与转向角速度。
- 本地停止词整句匹配，避免“取消夹紧”之类误拦截。
- Twist／停车／舵机 rosbridge payload 的主题、关节 id、数值格式、边界校验。
- 严格 JSON 提取、栅栏／注释拒绝、移动和舵机计划、空计划需可读说明。
- 超速、零运动、超过 16 步、超长移动／等待、非法舵机范围与时长、未知字段等拒绝路径。
- AI Base URL 仅允许 HTTPS 或本机模拟器 HTTP；Key／模型／地址配置校验与不持久化属性。
- 四元数 yaw、位姿、坏数据；真实电池 Float32 毫伏与 `voltage` 字段归一化；AI 遥测提示电压格式。

四车新增覆盖：

- 四车顺序、默认地址（1 号 `.150.3`／2 号 `.150.2`／3、4 号空）、角色，以及 DeepSeek 默认模型为 `deepseek-flash`。
- 旧单车型只有一个 `host` 时只迁移给选中的车；显式保存的每车 host（包括空串）优先于旧值和默认值。
- 未知 selectedId 回退 1 号车；`updateHost` 只改目标车、忽略未知 id；host 最长 120 字符；与邻居车的隔离。

最终构建日志见工作区临时备份 `.work/android-multicar-final-build.log`（非交付文档）：`BUILD SUCCESSFUL in 31s`，`42 actionable tasks: 7 executed, 35 up-to-date`，脚本退出 0。

## 3. 最终 APK

- 路径：`dist/CarPilot-debug.apk`（与 `app/build/outputs/apk/debug/app-debug.apk` 哈希一致）
- 大小：`12,855,769` 字节
- SHA-256：`9a55f0830e3f915bc6a9f03e87d5ed9b375980115df2c999e617db6686262e87`
- 最终安装：在 MuMu 上先 `adb uninstall com.carpilot.android`（Success），再 `adb install dist/CarPilot-debug.apk`（Success，streamed 12,855,769 bytes），`am start -n com.carpilot.android/.MainActivity` 冷启动正常。
- 干净安装首屏：顶栏“当前 · 1 号车”，离线待连接；设置页选中 1 号车、地址 `192.168.150.3`、2 号车地址 `192.168.150.2`，3/4 号地址为空。证据：`docs/screenshots/01-vehicle-selector.png`。
- 本交付为 debug 签名包。最终包构建时只比通过 E2E 的同一份四车代码多改了 3/4 号车地址输入框占位提示文案，并在该最终包上再次做了安装、启动及 2 号车连接／急停验证。

## 4. 四车版端到端验证

模拟环境：`scripts/start-mock.ps1 -SecondVehicle`（随后也以其 `-Stop` 清理）。两个 mock 车分别是 `CAR 01`（ws 9090 / camera 8080）与 `CAR 02`（ws 9091 / camera 8081），标签由 `mock_vehicle.py --label` 控制；模拟 AI 在 `http://127.0.0.1:8089/v1`。

### 4.1 首轮包到四车包的升级、默认 1 号车

- 安装前旧单车型 SharedPreferences：`host=10.0.2.2, wsPort=9090, cameraPort=8080, aiProvider=CUSTOM, aiBaseUrl=http://10.0.2.2:8089/v1, aiModel=mock-robot, aiAutoExecute=false`。
- `adb install -r` 安装四车版并冷启动；迁移后 1 号车默认选中，进设置显示车辆地址 `10.0.2.2`（来自旧值，而不是默认 `.150.3`）。
- 进设置后再连接，观察到 prefs：`vehicle_selected=car_1, vehicle_host_car_1=10.0.2.2, vehicle_host_car_2=192.168.150.2, vehicle_host_car_3="", vehicle_host_car_4=""`，全局 `wsPort=9090, cameraPort=8080`。旧 `host` 仅作用于选中车。
- 连接 1 号车成功，界面 `车辆在线 · 画面正常`、`LIVE`、`CAM :8080`、`CAR 01`、`电池 12.60 V`、`x 1.25 y -0.50 · 90°`；mock 8080 `connections=1`，8081 `connections=0`。截图 `docs/screenshots/02-car1-remote.png`。
- 重置两车指令计数，在 1 号车按住前进 900 ms：`CAR 01 twist_total=10, nonzero=9, stops=1, last_linear_x=0.0`；`CAR 02 connections=0, twist_total=0`。证明按住行驶、松开零速，且未波及另一台。

### 4.2 已连接状态下切到 2 号车：旧车停车断开，其他车不加指令

- 在 1 号车仍连接时点设置 → 2 号车卡片，截图 `docs/screenshots/03-car2-selected.png`。
- 新状态：`当前 · 2 号车`、2 号车高亮、地址 `192.168.150.2`、未连接。
- `CAR 01`：`connections 1→0, twist_total 10→11, stop_total 1→2, last_twist.linear.x=0.0`，即 App 切换前向旧车发零速并断开；`CAR 02` 仍 `connections=0, twist_total=0`，未收到旧车停车或误动作。
- prefs：`vehicle_selected=car_2`、`vehicle_host_car_2=192.168.150.2`（默认），`vehicle_host_car_1=10.0.2.2`，全局端口仍 `9090/8080`。说明每车地址独立，全局端口共享。

### 4.3 2 号车独立地址／端口、手动遥控

- 通过设置 UI 把 2 号车地址改为 `10.0.2.2`，把全局 rosbridge 端口改 `9091`、摄像头端口改 `8081`。连接成功：顶栏 `当前 · 2 号车`，`CAM :8081`，画面标签 `CAR 02`、`LIVE`、遥测正确；mock 8081 `connections=1`，8080 `connections=0`。截图 `docs/screenshots/04-car2-remote.png`。
- 重置两车后，在已连接车 2 上按住前进键 900 ms 松手：`CAR 02 twist_total=10, nonzero=9, stops=1, last_nonzero_twist.linear.x=0.06, last_twist.linear.x=0.0`；`CAR 01 twist_total=0`。过程中另一次点按转向键收到 `angular.z=-0.4`，也表明转向映射正常。
- 地址修改后 prefs：`vehicle_host_car_2=10.0.2.2`、`vehicle_host_car_1=10.0.2.2`；selected 与 host 对应正确。

### 4.4 2 号车 AI 规划、人工确认、执行

- 在设置页输入临时 Key `test-key-fourcar`（不落盘；界面遮罩），AI Base URL 沿用 `http://10.0.2.2:8089/v1`、模型 `mock-robot`。AI 助手显示在线与画面就绪，顶栏/状态徽标明确当前是 2 号车。
- 点快捷示例“前进 1 秒后停车”再点发送；mock `/mock/requests`：`count=1, mode=default, model=mock-robot, authorization=Bearer test-key-fourcar`。
- 界面返回三步待确认计划：前进 `0.060 m/s · 1.0 s`、云台俯仰→1300／夹爪→1750、立即停车；截图 `docs/screenshots/05-ai-plan.png`。**确认前**两车 `twist_total=0, servo_total=0`，没有提前控制。
- 点“执行已选步骤 (3)”约 3 秒后三步全部“已完成”，按钮变“再次执行已选 (3)”；截图 `docs/screenshots/06-ai-done.png`。读取：
  - `CAR 02`：`twist_total=16, nonzero_twist_total=10, stop_total=6, servo_total=1, last_twist.linear.x=0.0`；`last_servo={"duration":0.8,"state":[{"id":[1],"position":[1300],"offset":[0]},{"id":[4],"position":[1750],"offset":[0]}]}`。
  - `CAR 01`：`connections=0, twist_total=0, servo_total=0`，全程没有被驱动。
- 因此最终四车版的 AI 接入、带 Key 的兼容请求、人工确认、执行及只作用于当前车均已实测。

### 4.5 带待确认计划切换 3 号车：清计划、旧车停车

- 在 2 号车再次生成待确认三步计划（界面存在“执行已选步骤 (3)”），尚未执行就在设置切到 3 号车。
- 切换后：`CAR 02 connections 1→0, twist_total 16→17, stop_total 6→7, last_twist.linear.x=0.0, servo_total=1`；`CAR 01 twist_total=0`；mock AI `requests` 保持 2（没有新请求）。`CAR 02` 得到一次零速并断开，没有再收到舵机或移动。
- UI 变“当前 · 3 号车”“车辆离线／画面离线”，AI 助手回到“告诉 AI 你想让小车做什么”起始页，旧对话与待办计划消失；截图 `docs/screenshots/07-switch-clears-assistant.png`。证明待确认计划不会跨车继续生效。
- 在 3 号车（地址空）点连接：红条“请填写车辆地址”，顶栏“连接失败 · 请查看设置”；两台 mock 的连接／计数均不变。提示旧车的现场地址需要填入。

### 4.6 重启保存、安全边界

- 强制停止并重启 App 后仍为 3 号车、地址空、提示“旧车·仓库未提供地址...”，之前全局端口 `9091/8081` 及每车 host 保留；SharedPreferences 中**没有 `apiKey` 字段，也没有测试 Key 字符串**，重启后 Key 必须重输。
- 切换期间没有向其他三车发停车或运动；旧车停车依赖已经建立的同一条 WebSocket，先发零速再关闭。进程被杀或 Wi-Fi 突然中断时的最后一条零速不能由 Android 应用层保证送达，需要车端 watchdog／超时兜底。
- App 未实现、未触发红绿灯停车、巡航、避障、会车与抓拍；仅展示四车职责并单控选中车。

### 4.7 最终 APK 补充：手动急停

最终包干净安装前，在 2 号车连接在线状态下重置计数，通过后台 `adb shell input swipe 1060 250 1060 250 4000` 持续按住前进，约 1.3 秒时点顶部急停，再等按住手势结束和 700 ms：

```text
急停后约 0.8 s：CAR 02 twist_total=12, nonzero=11, stop_total=1, last_twist.linear.x=0.0
松手后再等 0.7 s：twist_total=12, nonzero=11, stop_total=1, last_twist.linear.x=0.0（无新运动）
CAR 01 全程：twist_total=0
界面：待命 · 零速度；截图 docs/screenshots/08-emergency-stop.png
```

急停后自动按住状态被清除，手势释放时没有恢复运动或增加命令。

## 5. 单车型前序验证（历史，单独保留）

四车扩展前，首轮单车型版本已在 MuMu 上完成并全部通过：

- 13 个单车型核心 JVM 测试全部通过。
- 连接、遥测 `电池 12.60 V`、位姿、按住前进松手零速。
- 真实请求形态的 mock AI：Key 只在 `Authorization` 头，模型名、提示词遥测摘要正确；确认前无指令；执行后三步完成并最终零速、舵机 payload 正确。
- `slow` 六秒慢动作执行中急停：AI 请求／计划取消、零速、观察窗口无新运动、待确认计划清除。
- `badplan` 超速计划被拦截且不下发；本地停止词不消耗模型请求、不请求模型。
- 自动执行开关、连接／画面状态变化、离开遥控页停止等界面检查。

这些结果不等同于四车版或最终包的重新执行结果；最终四车包重点复测了上述 4.1–4.7 的多车路径及急停。四车版复用同一 `AppViewModel`、`core` 校验器与网络层；新增车辆档案、保存与切换逻辑由 4 个新增单测和 E2E 覆盖。

## 6. 工具脚本与证据

- `scripts/build-debug.ps1`：最终运行成功，自动处理中文路径 ASCII 映射并释放，打印最终 APK 路径与 SHA-256。
- `scripts/start-mock.ps1 -SecondVehicle`：三进程启动成功，8080/8081 `/mock/status` 分别返回 CAR 01/CAR 02，8089 `/health` 200；`-Stop` 后本次进程停止，8080/8081/8089/9090/9091 均无监听，PID 文件移除。
- `scripts/start-mock.ps1`（无开关）与 `-Stop` 在首轮验证中通过；代码只额外增加可选第二车，单车型调用保留。
- `mock_vehicle.py` 新增 `--label`；双车分别以 `--ws-port/--http-port` 隔离，并分别记录命令日志。
- 截图全部保存在 `docs/screenshots/`：`01-vehicle-selector.png`、`02-car1-remote.png`、`03-car2-selected.png`、`04-car2-remote.png`、`05-ai-plan.png`、`06-ai-done.png`、`07-switch-clears-assistant.png`、`08-emergency-stop.png`。画面上的 `CAR 01`、`CAR 02` 标签是 mock 画面；没有真实小车实物图。
- 最终环境：Mocks 已停止；MuMu 中安装的是最终 `dist/CarPilot-debug.apk`，应用数据已清除并冷启动，默认在 1 号车离线态，不含测试 Key、旧会话或临时配置。测试期间手动创建的旧 `CarPilot-Android/` 草稿不属交付路径，已清理。

## 7. 实车接入前仍需验证的风险

1. 2–4 号车底盘速度／方向、舵机实际限位与方向可能不同于参考 1 号车；当前共享同一速度档与标定预设，尤其 2 号车需逐车确认。
2. 各车 Wi-Fi／有线网段、防火墙是否允许手机访问 rosbridge 与视频端口；当前文档的 1、2 号默认地址来自计划书，尚未验证现场 DHCP／热点是否变化。
3. `/odom` 与 `/ros_robot_controller/battery` 在每台车的实际采样频率、消息延迟、主题重映射；当前解析按参考仓库与 mock 实现。
4. 切换前“向旧车发零速”只能覆盖连接仍正常的场景；Wi-Fi 突然断开／进程被杀时最后一条零速可能无法到达，需要车端失联停车兜底。
5. 运行中的巡航业务是否能安全接受 App 的接管／停车、退出巡航后能否按要求恢复，需和车端及后端团队联调；本 Android 端不参与自动巡航状态机。
6. 真实模型的 JSON 遵循率、延迟、限流与错误码；目前只有离线兼容 mock 和严格解析／校验单测。
7. 横向 1600×900 已验证；其他车机／手机分辨率、竖屏与软键盘遮挡需真机适配。
