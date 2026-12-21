# CarPilot · Android 四车展示遥控与 AI 指令台

CarPilot 是集成在本仓库 `app_android/` 下的原生 Android 展示端：在一个座舱里选择 **1–4 号小车**、查看当前车的摄像头与遥测、用手柄式按键遥控，并把自然语言交给 OpenAI 兼容大模型生成**受安全校验约束的动作计划**，经人工确认后执行。

它对应实训室展示需求中“手机端选择小车、遥控、接入 AI 大模型”的部分：**一次只控制选中的一台车**，不并行控制四台，也不替代车端或后端的自动巡航、红绿灯停车、避障、会车或违章抓拍业务。网页与后端目录不在本次改动范围。

> **验证边界（请先读）**
> - 已在 **MuMu 模拟器（Android 15，1600×900）** 上用项目自带的双模拟小车、模拟 OpenAI 兼容模型完成四车版端到端验证。
> - **尚未在真实小车上测试，也尚未调用真实的 DeepSeek／通义千问线上模型**（本次没有真实 API Key）。
> - 真车协议、遥测字段与舵机标定已对照工作区里的参考车实现；首次上车请先架空车轮、核对方向和标定，再低速测试。

| 四车选择（全新安装的默认状态） | 1 号车：实时画面与手柄式遥控 |
| --- | --- |
| ![设置页：四车卡片、每车地址与切换安全说明](docs/screenshots/01-vehicle-selector.png) | ![1 号车在线，画面标签 CAR 01](docs/screenshots/02-car1-remote.png) |

| 切换到 2 号车，独立地址与端口 | 2 号车在线，AI 配置与遥控仍可用 |
| --- | --- |
| ![切换到 2 号车后的提示、地址和顶栏徽标](docs/screenshots/03-car2-selected.png) | ![2 号车在线，画面标签 CAR 02、CAM 8081](docs/screenshots/04-car2-remote.png) |

| 2 号车：大模型生成待确认计划 | 确认后三步执行完成并自动停车 |
| --- | --- |
| ![AI 计划：前进、云台俯仰与夹爪、停车，尚未下发控制](docs/screenshots/05-ai-plan.png) | ![三步计划全部完成，可再次执行](docs/screenshots/06-ai-done.png) |

| 带着待确认计划切换 3 号车：清计划、旧车停车断开 | 最终四车版：按住前进时急停，松手后无新运动 |
| --- | --- |
| ![切到未配置的 3 号车，AI 对话与待办计划清空](docs/screenshots/07-switch-clears-assistant.png) | ![2 号车在最终四车版中在线，急停后待命零速度](docs/screenshots/08-emergency-stop.png) |

可直接安装的包：[dist/CarPilot-debug.apk](dist/CarPilot-debug.apk)。

## 已实现的功能

| 模块 | 行为 |
| --- | --- |
| 四车选择 | 固定四车档案：**1 号车／2 号车**为新车、长路线物流运输；**3 号车**为旧车、小圈巡航与信号灯停车展示；**4 号车**为旧车、小圈巡航与违章抓拍展示。1 号车默认 `192.168.150.3`，2 号车默认 `192.168.150.2`；3、4 号车在仓库中无地址，默认留空并要求按现场网络填写。 |
| 单控与安全切换 | 设置页 2×2 卡片或顶栏徽标都能看出当前车。切换时先停止并断开旧车（向旧车发零速），取消 AI 生成／执行与待确认计划、清空 AI 对话和手动按键；**只对原车发停车，不会给其他三台车发指令**。选择当前已选车是空操作。 |
| 设置保存与迁移 | 当前选择、每台车的车辆地址分别保存；rosbridge 端口与摄像头端口是全局设置。旧单车型的 `host` 首次升级时只迁移给当时选中的车，随后以每车地址为准；旧车显式地址为空时不会被默认地址覆盖。 |
| 车辆连接 | 一次只连接一台已选车：rosbridge v2 over WebSocket（默认 `9090`）；连接失败、断线会清空控制状态并提示；切后台主动断开并尝试停车。 |
| 实时画面 | 当前车的 web_video_server MJPEG（默认 `8080`，`/stream?topic=/image_raw&type=mjpeg`）；增量解析 JPEG 边界；断流自动重连；最新帧仅留内存。切换后旧画面、旧遥测不混入新车。 |
| 遥测 | `/odom` 解析位置与四元数 yaw；`/ros_robot_controller/battery` 兼容 `data: Float32(mV)` 与部分固件的 `voltage(mV或V)`。真实小车没有百分比时显示纯电压（例如“电池 12.60 V”），不伪造电量。 |
| 手动遥控 | 前进／后退、左移／右移、左转／右转可组合；按住每 100 ms 发 Twist，松开立即发零速；三档速度 `0.06 / 0.10 / 0.15 m/s`，转向 `±0.4 rad/s`。 |
| 快捷舵机 | 六个参考车预设：前视、俯视、夹爪张开、夹爪夹紧、升降臂抬起、升降臂降下；发送与参考车一致的 rosbridge 舵机 payload。预设为**共享参考标定**，没有为 2–4 号车分别标定。 |
| AI 指令台 | 内置 DeepSeek、通义千问，以及任意 OpenAI 兼容 `/chat/completions` 网关；仅文本与遥测摘要，不向模型上传图像；模型只可输出 JSON 动作计划，由 App 解析、校验并展示步骤。切换车辆会取消并清空 AI 会话。 |
| 人工确认 | 默认“生成后自动执行”关闭。生成后逐项勾选、可取消不需要的步骤，再点执行；模拟模型对普通指令返回 Move、Servo、Stop 三步示例计划。 |
| 急停 | 顶部红色按钮任何页面可用：发零速、取消生成／执行中的 AI 任务、清掉待确认计划与手动按键。已在动作的舵机脉冲不会回转归零，界面安全说明中明确提示。 |
| 本地停止词 | 含“停止／急停／取消”等整句停止词的输入在本地拦截，不消耗模型请求。 |
| AI 安全校验 | 严格 JSON；最多 16 步；移动合成速度上限 `0.15 m/s`、角速度上限 `0.4 rad/s`、单步最长 `30 s`；舵机只能使用 4 个关节及参考范围、时长 `0.1–10 s`；拒绝未知字段、越界、代码／额外说明等歧义输出。 |
| 执行期保护 | 执行前及执行中持续检查连接和最近 3 秒有画面新帧；动作周期重发 Twist／等待期间发零速，步骤边界停车，结束或异常再兜底零速。AI 执行期间手动驾驶与手动舵机互斥。 |
| 模型配置 | 默认关闭自动执行；API Key **只保存在进程内存**，不写 SharedPreferences、聊天记录或日志，关闭进程后要重新输入；设置页可显示／隐藏 Key 并说明安全边界。 |

## 1. 在本机模拟器中立即体验

### 环境

- Windows + PowerShell；本次构建用 JDK 17、Android SDK Platform 36、Gradle Wrapper 9.1。
- 本机已安装 Android Studio／SDK、MuMu 与 Python 3.12。模拟工具依赖见 [tools/requirements.txt](tools/requirements.txt)：`websockets>=13`、`Pillow>=10`。
- 手机端最低 Android 8.0（API 26），目标 API 36。

以下命令默认从 **`ClawPi智能小车/app_android/`** 目录执行：

```powershell
python -m pip install -r .\tools\requirements.txt
```

### 启动双模拟小车与模拟大模型

```powershell
powershell -ExecutionPolicy Bypass -File .\scripts\start-mock.ps1 -SecondVehicle
```

- 脚本启动三份进程：`CAR 01`（`ws 9090 / camera 8080`）、`CAR 02`（`ws 9091 / camera 8081`）与模拟 AI（`8089`）；健康检查通过后打印地址。
- 不加 `-SecondVehicle` 则只启动一台 `CAR 01` 和模拟模型，保持单车型最小演示。运行状态、日志、每车指令记录都在 `.mock-run/`。
- 停止本次启动的全部模拟进程：

```powershell
powershell -ExecutionPolicy Bypass -File .\scripts\start-mock.ps1 -Stop
```

- 可用 `http://127.0.0.1:8080/mock/status`、`http://127.0.0.1:8081/mock/status` 查看各车连接、最近收到的 Twist／舵机指令；`http://127.0.0.1:8089/mock/requests` 查看模拟模型请求的模型名、鉴权与文本；`http://127.0.0.1:8089/health` 做健康检查。
- 模拟画面是带 `MOCK CAMERA`／`NOT A REAL ROBOT` 和 `CAR 01`／`CAR 02` 字样的合成图，只用于调试。

### 连接 MuMu、安装、打开

本次实际验证的 MuMu ADB 地址是 `127.0.0.1:16416`；不同机器／启动方式端口可能不同，用 `adb devices` 或 MuMu 的 ADB 信息确认。

```powershell
adb connect 127.0.0.1:16416
adb devices
adb -s 127.0.0.1:16416 install -r .\dist\CarPilot-debug.apk
adb -s 127.0.0.1:16416 shell am start -n com.carpilot.android/.MainActivity
```

模拟器里访问宿主机是 `10.0.2.2`；本次已在当前 MuMu 实例验证可用。全新安装默认选中 **1 号车**、地址为 `192.168.150.3`、处于离线待连接状态。

### 在 App 中切换车辆、遥控、接 AI

1. 底部进 **设置**，最上方“选择小车”中点目标卡片。顶栏“当前 · N 号车”和卡片高亮会同步变化。
2. 在“车辆连接”填该车地址与端口：
   - **1 号车接双模拟车中的 CAR 01**：车辆地址 `10.0.2.2`，rosbridge `9090`，摄像头 `8080`。
   - **2 号车接双模拟车中的 CAR 02**：先点“2 号车”，车辆地址用 `10.0.2.2`；全局 rosbridge 端口改 `9091`、摄像头端口改 `8081`。
   - 3、4 号车地址为空，连接前会有“请填写车辆地址”的校验提示；接入现场旧车时填实际 IP，端口按该车服务确认。
3. 点 **连接车辆**，状态应变为“车辆在线 · 画面正常”。1 号车画面标签是 `CAR 01`、端口 `8080`；2 号车是 `CAR 02`、端口 `8081`。切到底部 **遥控**，在双模拟车下遥测显示 `电池 12.60 V`、`x 1.25 y -0.50 · 90°`。
4. 按住“前进”等按钮，松手后对应 mock 的 `last_twist` 应为零；另一台 mock 的指令计数应保持不变。顶部 **急停** 随时可发零速。切换车辆前无需手动断开，App 会先向旧车发零速再断开。
5. 设置页滚到 **AI 大模型**，选 **自定义**：Base URL `http://10.0.2.2:8089/v1`，模型 `mock-robot`，API Key 填任意非空测试串；模拟模型没有绑定某辆车，但 App 的**当前选中车、连接和画面**决定哪些 AI 计划允许执行，控制指令只发给当前车。
6. 底部进 **AI 助手**，点快捷示例“前进 1 秒后停车”，它会先填入输入框，再点“发送”。约一秒后出现三步计划（前进 `0.060 m/s · 1.0 s` → 云台俯仰 `1300`／夹爪 `1750` → 立即停车），先不要点执行。点“执行已选步骤”后应看到三步已完成；**若此时换车，计划会立即被清掉，不会借旧计划给新车发动作。**

可测试的特殊文本（仅模拟模型识别用户指令开头部分）：

| 输入 | 模拟模型行为 | 预期 App 行为 |
| --- | --- | --- |
| 任意普通指令或点快捷示例 | 返回三步默认计划 | 只展示待确认计划，不立即发控制指令 |
| `slow` | 返回前进 `0.06 m/s`、`6 s`，再停车 | 人工点执行后约 6 秒自动停车；中途点急停立即停发零速并清计划 |
| `badplan` | 故意返回 `0.9 m/s` 超速计划 | App 拒绝并展示“模型计划未通过安全校验”，不发指令 |
| `停止`、`急停` 或 `取消`（整句） | 不会被请求 | 本地急停，并说明未请求模型 |

> 真实大模型所需的 Base URL 不带 `/chat/completions`；填官方根地址、`/v1` 或自定义网关前缀即可，App 会拼上 `/chat/completions`。DeepSeek 默认 `https://api.deepseek.com` ／ `deepseek-flash`；通义千问默认 `https://dashscope.aliyuncs.com/compatible-mode/v1` ／ `qwen-plus`。两者的真实 API 本次未验证。

## 2. 构建

推荐直接用 Android Studio 打开 `ClawPi智能小车/app_android`（Gradle JDK 17、Android SDK 36）。

命令行可重现构建（本次已运行通过）：

```powershell
powershell -ExecutionPolicy Bypass -File .\scripts\build-debug.ps1
```

- 脚本会运行 `:app:testDebugUnitTest` 和 `:app:assembleDebug`，最后打印 APK 路径与 SHA-256；dist 包在构建后由本次交付流程复制，日常重新构建可把新产物再复制到 `dist/`。
- JDK 从 `JAVA_HOME` 取；若未设置则尝试本机路径 `C:\Users\AAA\AndroidToolchain\jdk-17.0.21.1+2`；其他位置用 `-JavaHome "D:\path\to\jdk17"`。
- 当前工作区在中文目录下。Gradle 的 Windows 测试工作进程会把非 ASCII classpath 写坏；脚本检测到非 ASCII 路径时临时 `subst` 一个空闲盘符（例如 `S:`）构建，结束自动解除映射，产物仍在真实项目目录。Android Studio 自带 Gradle 环境通常可直接打开；命令行遇到测试 worker 找不到类时请用脚本。
- 这是 debug 签名包，只用于开发／演示；正式发布需自行配置 release keystore 和签名策略。

## 3. 接真实小车

App 对车辆协议来自工作区里的 `_小车参考/intelligent_car-git`（以及本仓库参考）并对照其配置与遥测代码核对；没有修改参考仓库。

| 用途 | App 行为 |
| --- | --- |
| 连接 | `ws://<车辆地址>:9090/`（或设置里的全局 rosbridge 端口），rosbridge v2 `subscribe`：`/odom`（节流 100 ms）、`/ros_robot_controller/battery`（1000 ms）。 |
| 底盘 | publish `/controller/cmd_vel`，`geometry_msgs/Twist`；x 前进／后退、y 左右平移、z 角速度。 |
| 舵机 | publish `/ros_robot_controller/pwm_servo/set_state`：`{"duration":0.8,"state":[{"id":[1],"position":[1300],"offset":[0]}]}`；关节 id 1=俯仰、2=偏航、3=升降臂、4=夹爪。 |
| 画面 | `http://<车辆地址>:8080/stream?topic=/image_raw&type=mjpeg`（端口可改），车辆需启动 `web_video_server`。 |
| 车端要求 | `rosbridge_websocket` 与视频服务对手机局域网可达；各端口按实车确认。 |

### 四车档案与地址来源

| 车 | 展示职责 | App 默认地址 | 说明 |
| --- | --- | --- | --- |
| 1 号车 | 新车 · 长路线物流运输 | `192.168.150.3` | 实训室计划书中的有线默认地址；热点／STA 地址以实车为准。 |
| 2 号车 | 新车 · 长路线物流运输 | `192.168.150.2` | 同上。 |
| 3 号车 | 旧车 · 小圈巡航 · 信号灯停车 | 空 | 仓库未提供网络参数；连接前在设置里填现场地址。 |
| 4 号车 | 旧车 · 小圈巡航 · 违章抓拍 | 空 | 同上。 |

- 计划书中的“一号车跑长路线；3 号车监听红绿灯、4 号车不监听红绿灯用于违章抓拍”等职责已在 App 里作为选车标签展示，**巡航、避障、会车、红绿灯信号接入与违规识别仍由车端／后端业务负责**。
- 切换车不会启动、停止或更改其他车的巡航状态。参加演示前请先与车端确认哪些车正在跑巡航，避免在巡航中误接管原车；如需安全退出巡航，应由现场按原车流程处置，不把 App 当巡航控制端。

### 首次实车上电前检查

1. **先架空车轮或断开动力**，只连遥测与视频；确认电池显示的是实际电压（毫伏换算），而不是旧模拟器的伪造百分比。
2. 核对左右平移、转向、前进方向；如方向相反请停下检查，不要直接改速度档。
3. App 的云台、夹爪、升降臂脉冲值来自参考仓库 **1 号车**：俯仰 1150–2250、偏航 650–2350、升降臂 1200–2000、夹爪 1500–2000；预设值为前视 1500、俯视 1300、夹爪开 2000、夹爪紧 1500、半开 1750、升降臂抬 1200、降 1700。**不同车可能方向相反或机械极限不同**；2 号车虽然是同型新车，本次也没有逐车标定，先发单关节小范围脉冲确认，再使用预设。
4. 从慢档 `0.06 m/s` 开始，保持人手在急停旁。急停只保证后续下发零速，不能物理瞬停惯性，也不会让正在动作的舵机回到原位。
5. AI 规划中的模型只收到文字和遥测摘要，不能看画面；涉及避障、识别等任务请由人判断，不要把它当作视觉自动驾驶。
6. 真实大模型须用 HTTPS 地址；App 仅允许 `localhost`、`127.0.0.1`、`::1`、`10.0.2.2`、`10.0.3.2` 使用明文 `http://` 调试。Key 关闭 App 后不保留，重启需重新输入。

## 4. 代码结构

```text
app_android/
├─ app/src/main/kotlin/com/carpilot/android/
│  ├─ MainActivity.kt / AppViewModel.kt     # 生命周期、四车选择/迁移、连接会话、互斥控制、AI 与执行状态机
│  ├─ core/                                 # 可脱离 Android 界面测试的纯逻辑
│  │  ├─ VehicleProfile.kt                  # 四车档案、每车地址恢复/迁移、host 隔离更新
│  │  ├─ RobotModel.kt / Telemetry.kt       # 按键向量、Twist/遥测、电压归一化与位姿
│  │  ├─ RosPayloads.kt                     # 精确 rosbridge payload
│  │  ├─ StrictJson.kt / Plan.kt            # 严格 JSON、动作计划、安全校验
│  │  ├─ AiConfig.kt / AiPrompts.kt         # 供应商默认值、URL 规则、系统提示词
│  │  └─ MjpegParser.kt                     # 增量 JPEG 边界解析
│  ├─ data/
│  │  ├─ RosBridgeClient.kt                 # WebSocket、订阅、心跳
│  │  ├─ MjpegCameraClient.kt               # 视频流读取、重连
│  │  └─ OpenAiCompatibleClient.kt          # 异步 HTTP、超时/错误处理、Key 只进请求头
│  └─ ui/                                   # Compose 座舱主题、遥控、AI 指令台、设置与四车选择器
├─ app/src/test/kotlin/.../
│  ├─ ControlCoreTest.kt                    # 13 个单车型核心 JVM 单元测试
│  └─ VehicleGarageTest.kt                  # 4 个四车档案/迁移/地址隔离测试
├─ tools/                                   # 模拟 rosbridge/MJPEG 车（支持 --label）、模拟 OpenAI 兼容模型
├─ scripts/                                 # start-mock.ps1（可 -SecondVehicle）、build-debug.ps1
├─ docs/                                    # 截图和验收记录
└─ dist/CarPilot-debug.apk                  # 本次最终可安装包
```

职责分层：`core` 不依赖界面与 Android 组件（JVM 单测覆盖协议、映射、校验、四车档案）；`data` 处理网络；`AppViewModel` 把用户操作、连接代次 token、车辆选择、AI 请求 id 与执行 id 关联，丢弃过期回调；`ui` 只渲染状态和派发事件。四车切换复用同一套网络／控制组件，没有为每台车复制连接代码，也没有引入新的运动控制算法。

## 5. 本次验证摘要

详见 [docs/VERIFICATION.md](docs/VERIFICATION.md)。

- 最终构建脚本 `BUILD SUCCESSFUL in 31s`；**17 个单元测试全部通过**（`ControlCoreTest` 13 + `VehicleGarageTest` 4；0 failed / 0 errors / 0 skipped）。
- 最终 APK `12,855,769` 字节，SHA-256 `9a55f0830e3f915bc6a9f03e87d5ed9b375980115df2c999e617db6686262e87`；已干净卸载／安装到 MuMu 并能冷启动。
- **旧版升级**：从首轮单车型安装升级后，旧 `host=10.0.2.2` 只迁移给默认 1 号车，2 号车保留自己的默认地址；1 号车连 `8080` 显示 `CAR 01`。按住前进 900 ms：`CAR 01 twist_total=10, nonzero=9, stops=1, last_x=0`，`CAR 02 twist_total=0`。
- **切到 2 号车**：1 号车收到零速并断开（`connections 1→0, twist 10→11, stops 1→2`，最后零速），2 号车未收到误动作；将 2 号车 host 设为 `10.0.2.2`、端口 `9091/8081` 后在线，画面 `CAR 02`、`CAM 8081`。
- **2 号车手动与 AI E2E**：按住前进 900 ms，`CAR 02 twist_total=10, nonzero=9, stops=1, last_nonzero_x=0.06, last_x=0`，`CAR 01` 全程为 0。AI 请求带 `Bearer test-key-fourcar`、`model=mock-robot`；确认前三步计划待定且两车 Twist=0；确认后 `CAR 02 twist=16, nonzero=10, stops=6, servo=1`，最后零速、正确舵机 payload；`CAR 01` 始终为 0。
- **带待办计划切到 3 号车**：`CAR 02` 收到停车并断开（`twist 16→17, stops 6→7, last_x=0`），`CAR 01` 不变，AI 请求数不增加；App 的当前车变 3 号车、AI 起始页替代原计划，旧对话清除。3 号车默认空地址点连接被校验拦截。
- **最终四车包急停**：2 号车按住前进期间点急停，`CAR 02 twist_total=12, nonzero=11, stops=1, last_x=0`，松手后再等 700 ms 数值不再变化，界面“待命 · 零速度”，`CAR 01` 为 0。
- 首轮单车型包还验证了 `slow` 执行中急停取消 AI 任务、`badplan` 超速计划拒绝、本地停止词不消耗模型请求等；最终多车包继续使用同一核心校验器，并验证了新的切车取消路径。详细区分见验收记录。

## 6. 来源、技能与未完成事项

- **Android skill**：通过 `npx skills` 检索，安装并参考官方 [`android/skills`](https://github.com/android/skills) 的 `android-cli` 技能；项目内保留在 `.agents/skills/android-cli/SKILL.md`。它指导了命令行布局／截图／输入等验证方式。
- **参考实现**：工作区已有 `_小车参考/intelligent_car-git` 的 Python/Tk 参考车代码以及本仓库原有实现，本项目的协议、控制约束、舵机标定及安全思路参考它；Android 工程是 `app_android/` 下的独立实现，未改动参考仓库和本仓库原有业务模块。
- **GitHub 同步未成功**：开始时检查了参考仓库远端 `https://github.com/lxc331/intelligent_car.git`；在中文目录执行 `git fetch --all --prune` 报 `fatal: unable to access ... Recv failure: Connection was reset`，后续连通性重试仍受限。因此本次使用工作区中已有的本地参考快照开发；**没有把 Android 工程 push 到 GitHub，也没有新建远端仓库或提交**。当前 `ClawPi智能小车` 工作树中的 `app_android/` 是未提交的新增内容。网络恢复后先 `git fetch` 核对远端增量，再按团队流程审查并提交。
- **未完成／需后续确认**：真实 1–4 号车网络与联调、真实模型密钥线上请求、2–4 号车舵机逐车标定、发布签名、真机横竖屏 UI 适配与 release 构建。本次模拟器按 1600×900 横屏验证；不同比例和竖屏仍应真机检查。
