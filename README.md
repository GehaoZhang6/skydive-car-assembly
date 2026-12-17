# 机械臂装小车：给 Skydive 用的仿真测试台

Isaac Sim 6.2 里的一张工作台：一台 Franka Panda 机械臂，一套两驱小车散件（4 个轮子在左边的轮架上，电池、控制板、超声波传感器在右边的零件盘里），底盘固定在中间的支架上。机械臂只能通过一个网页面板上的按钮控制，Skydive 看着网页、点按钮，把零件装到底盘上。装上一个算一步，得分 = 装上的零件数 / 要求的零件数。

![Skydive 看到的面板（upright_wheel 开局）](docs/images/panel.jpg)

## 结果：`upright_wheel` 连跑 20 局，20 局成功

车侧立在支架上，左前电机轴朝上；Skydive 要从短柱上夹起轮子，抬过车身，套到轴上。每局开局摆放相同（seed 0），上限 900 秒，轮子掉到桌面即判负。

| 项目 | 中位数 | 范围 |
|---|---|---|
| 单局用时（第一次点按钮到 DONE） | 118 s | 107–142 s |
| 面板指令 | 56 条 | 50–62 条 |
| 松手时轮子中心离轴心（水平） | 0.2 mm | 0.1–2.1 mm |
| Skydive 延迟：一帧画面拍下 → 它的点击传回本机 | 0.37 s | p95 0.84 s |

- 时间分配：夹起轮子 62 s，搬到车上方 45 s，对准并放下 10 s。移动指令里 77% 是 40 mm，18% 是 10 mm，4% 是 2 mm。
- 按钮最小一步 2 mm，所以 0.2 mm 是这个目标位置在 2 mm 格点上能到的最好结果；16 局在 0.5 mm 以内，其余 4 局差 1–2 mm。
- 20 局里有 15 局把轮子夹偏了 10–20 mm，最后仍然对准的是轮子本身。
- 同一任务、同一开局，换相机之前（只有原来的 SIDE / TOP，腕部相机看不全手指）5 局只成功 1 局：2 局轮子掉在桌上，2 局偏了 12–24 mm 就点了 DONE。改动是两个往下斜看的特写、电机上的红色对位标记，以及对准手指的腕部相机，见下文。

复现这些数字：`python tools/analyze_series.py <系列目录名>` 和 `python tools/latency_series.py <系列目录名>`（只需要 numpy，读 `runs/` 里已有的记录）。

## 文件

| 路径 | 内容 |
|---|---|
| `run_sim.bat` / `run_sim.py` | 启动仿真和网页面板 |
| `assembly/scene_usd.py` | 工作台、底盘、零件、相机、灯光（纯 USD） |
| `assembly/parts.py`, `layout.py` | 零件尺寸、安装位置和公差，开局摆放（按 seed 随机） |
| `assembly/kinematics.py`, `control.py` | Panda 运动学和逆解；把按钮指令变成关节目标，判断“碰到东西”“够不着” |
| `assembly/fit.py`, `session.py` | 判断零件是否对准、卡入，计分，记录日志 |
| `assembly/isaac_backend.py` | Isaac Sim 部分：加载场景和 Franka，步进物理，渲染相机 |
| `web/index.html` | 给 Skydive 的面板 |
| `web/operator.html` | 给操作员的监控页：实时评分、复制提示词、换任务/换 seed |
| `assembly/prompts.py` | 给 Skydive 的提示词（中英文；Skydive 服务端只接受 2048 字符以内） |
| `tools/isaac_selfcheck.py`, `tools/oracle.py` | 自检：脚本装配器只按面板按钮，在 Isaac 里把车装完，存图 |
| `tools/test_fake.py`, `tools/fake_backend.py`, `tools/test_http.py` | 不开 Isaac 的快速逻辑测试；只走网页接口的测试 |
| `tools/skydive_supervisor.py` | 在 WSL 里连跑多局：每局重置、启动 freefall、换连接、录屏、写 `summary.csv` |
| `tools/tunnel_win.py`, `tools/tunnel_wsl.py` | Windows ↔ WSL 的面板中转 |
| `tools/wsl_display.sh`, `wsl_live_view.sh`, `wsl_record.sh` | WSL 里的虚拟屏 + Chrome、只读实时画面、录屏 |
| `tools/analyze_series.py`, `tools/latency_series.py` | 一个系列的分段用时、步长、精度和延迟统计 |
| `tools/dev/` | 搭建时排查 Franka 问题用过的一次性脚本 |
| `docs/images/` | README 里的图 |
| `runs/`, `previews/` | 每一局的记录、自检截图（不进 git） |

## 运行环境

- Isaac Sim 6.2，装在 `C:\isim\env`（conda 环境，Python 3.12）；装在别处就设环境变量 `ISAAC_PY` 指向它的 `python.exe`。启动脚本设了 `OMNI_KIT_ACCEPT_EULA=YES`，运行即表示接受 NVIDIA Omniverse 的 EULA。
- 机器人模型和材质从 NVIDIA 的在线资源库加载，需要联网。
- 测试用的显卡是 RTX 5070 Ti Laptop 12 GB。官方建议 16 GB，但这个场景小，实测四路相机 640×480 渲染约 37 ms 一帧。四路路径追踪相机加上物理，仿真大约以真实速度的 0.6 倍运行。
- 第一次启动会编译着色器，要等两三分钟，之后有缓存，启动约 20 秒。

## 启动

```
run_sim.bat                                 单个轮子，seed 0，只在本机打开
run_sim.bat --task full --seed 3            整车
run_sim.bat --host 0.0.0.0                  让局域网里的其他电脑（Mac）能打开面板
```

启动后：

- 面板（给 Skydive）：`http://127.0.0.1:8765/`
- 监控页（给操作员）：`http://127.0.0.1:8765/operator`
- 终端里会打印这一局给 Skydive 的提示词，监控页上也能一键复制。

常用参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `--task` | `one_wheel` | `one_wheel`（1 个轮子）/ `upright_wheel`（车开局就侧立、左侧朝上，从上面装左前轮）/ `flip_wheel`（先推拨杆把车立起来，再从上面装左前轮，见下文）/ `wheels`（4 个轮子）/ `modules`（电池+控制板+传感器）/ `full`（全部 7 个） |
| `--seed` | 0 | 零件开局摆放 |
| `--lang` | `en` | 提示词语言，`zh` 为中文 |
| `--views` | 四个都要 | 面板上显示哪些相机：`scene,wrist,side,top` |
| `--renderer` | `RealTimePathTracing` | 画质最好且能实时；卡的话换 `RaytracedLighting` |
| `--time-limit` | 3600 | 从第一次点按钮开始计时，秒 |
| `--gui` | 关 | 同时打开 Isaac Sim 窗口 |

难度参考：脚本装配器装整车要按 400 多下按钮，所以先从 `one_wheel` 开始。

### `upright_wheel`：车已经侧立，只装轮子

和 `flip_wheel` 用同一个支架，但开局就已经转到 90° 并固定，没有拨杆，也没有翻转这一步。轮子平躺在左边短柱上，从上面套到朝上的左前轴上。清单只有 “front-left wheel” 一项。

### `flip_wheel`：先把车立起来，再装轮子

两步任务，清单上有两项：“car stood up (left side up)” 和 “front-left wheel”，两项都完成才算通过。

- **翻转工装**：底盘夹在一个蓝色托架上，托架在小车右侧旁边有一根沿 x 方向的铰链（真实的 PhysX 转动关节，0–90°）。铰链上竖着一根顶上带圆球的橙色拨杆。夹爪闭合后，从拨杆左边把它往右推，托架绕铰链转起来。转过 20° 后，过死点弹簧接手（关节驱动的目标从 0° 换成 95°），小车翻到右侧、左侧朝上，拨杆平躺到桌上；到 88° 时锁住（驱动刚度加大，顶在 90° 的限位上）。之后两根左侧电机轴笔直朝上。这个任务里没有零件盘，免得挡住放倒的拨杆。
- 拨杆为什么竖在铰链正上方：最早把把手放在小车左侧，离铰链 16 cm。车一转，把手顶端往上抬得和往右移得一样快，几度之后就顶到夹爪手掌底下卡死了（BLOCKED）。拨杆在铰链正上方时，转动中它的顶端只往旁边走、还略往下降，就不会卡。
- **轮子**平躺在左边的灰色短柱上（轴竖直），从上方横着夹住轮胎，抬过小车（轴顶端离桌面约 175 mm），移到左前轴正上方往下放，落到黄色电机上后张开夹爪就卡入。车没立起来之前，轮子放到哪儿都不会卡入。
- **两个特写画面**（`upright_wheel` 和 `flip_wheel` 都用）：CLOSE-UP FRONT 代替 SIDE，从车头前方看左前电机，看左右对没对准、轮子有没有落到电机上；CLOSE-UP LEFT 代替 TOP，从机器人左侧看同一个电机，看前后对没对准。两台相机离电机很近，往下斜约 20°，能看到电机顶面和轴，夹爪在轮子上方时也不会挡住轴。原来的俯视和腕部相机在最后一步看不到轴：轮子自己挡住了，机械臂又挡住了整辆车。
- **红色对位标记**（同上两个任务）：电机正面和左侧面各有一条穿过轴心的红线，轴根部有一圈红环。轮子落到电机上以后轴被挡住，看轮子中间是否压在红线上就知道对没对准。

![两个特写：开局、故意偏 12 mm / 8 mm、对准、落到电机上、卡入](docs/images/upright_closeups.png)
- 判定用的是托架的实时位姿：装配位置在车身坐标系里定义，车转到哪里都适用。

## 和 Skydive 连起来

Skydive 目前只在 macOS 版 ChatGPT 桌面应用里能用，Windows 版还没出。所以仿真在这台 Windows 上跑，Skydive 在 Mac 上用浏览器打开面板：

1. 两台电脑连同一个局域网。
2. Windows 上 `run_sim.bat --host 0.0.0.0 --task one_wheel`。第一次会弹 Windows 防火墙提示，允许 Python 在“专用网络”上通信。
3. Windows 上 `ipconfig` 查本机 IPv4 地址，比如 `192.168.1.23`。
4. Mac 上用浏览器打开 `http://192.168.1.23:8765/`，确认能看到四个画面、按钮能动。
5. 从监控页复制提示词，交给 Skydive。
6. 在 Windows 上开着监控页看评分。

面板只接受按钮指令，没有别的接口能改仿真状态；监控页上的“重置/换任务”按钮不要让 Skydive 看到。

### 不用 Mac：在这台 Windows 后台跑（freefall + WSL 虚拟屏）

[freefall](https://github.com/colonelpanic8/freefall)（v0.8.1，MIT，非官方）是 Skydive 的第三方客户端。它的 Windows 模式会截主屏、用真实鼠标点，所以改用 WSL 里的 Linux 版加一块看不见的 Xvfb 虚拟屏。Skydive 只看得到、也只能点这块屏上的面板，不碰 Windows 桌面。

需要一个**有 Skydive 权限的 ChatGPT 账号**（目前是 Pro 或 Business Premium）。免费账号连接时会返回 `Skydive offer failed (HTTP 403 Forbidden)`。

1. 启动仿真：`run_sim.bat --task one_wheel`。
2. Windows 上开中转：`python tools\tunnel_win.py`。WSL 走 NAT，访问不到 Windows 的 127.0.0.1，这个脚本从 Windows 一侧主动连进 WSL，所以不用改防火墙，也不用改 `.wslconfig`。
3. WSL 里开虚拟屏和全屏面板：`wsl -d Ubuntu-22.04 -- bash /mnt/c/.../tools/wsl_display.sh`。这会启动 Xvfb `:99`（2048×1280）、`tunnel_wsl.py` 和 Chrome kiosk。
4. 登录：Windows 上运行 `freefall.exe --login`，再把 `%LOCALAPPDATA%\freefall\auth.json` 拷到 WSL 的 `~/.local/state/freefall/auth.json`（权限 600）。
5. 实时画面（可选）：`wsl -d Ubuntu-22.04 -- bash /mnt/c/.../tools/wsl_live_view.sh`，然后在 Windows 浏览器打开 `http://localhost:6080/vnc.html?autoconnect=1&view_only=1&resize=scale`。这是只读画面，带鼠标指针。
6. 开跑（连跑多局）：`wsl -d Ubuntu-22.04 -- python3 -u /mnt/c/.../tools/skydive_supervisor.py series <系列目录> <任务> <种子> <局数> <每局上限秒数>`，比如 `series /mnt/c/.../runs/series_flip_x20 flip_wheel 0 20 1800`。每局开始前脚本通过面板接口重置；结果逐局写进 `<系列目录>/summary.csv`。在系列目录里放一个名为 `STOP` 的文件，脚本会存好当前录屏后停下。

端口：仿真面板在 Windows 的 8765；WSL 里是 8766（`tunnel_wsl.py` 监听）。WSL 会把自己监听的端口映射到 Windows 的 localhost，如果 WSL 里也用 8765，仿真重启时这个端口会被 WSL 占走。

监管脚本为什么要换连接：第一次实跑时，单个连接发出约 180 条命令后，服务器就开始回 `Too many desktop commands are awaiting results`，之后的动作全被跳过。其实 freefall 每条命令都回了结果。所以脚本在一个连接跑满 140 条命令、机械臂停下时，断开并重连。重连时提示词末尾加一句"任务进行中，什么都没重置"。仿真不会重置。

运行目录里会多出这些文件：

- `screen_recording.mp4`：全程录屏，10 fps，带鼠标指针。
- `screens/`：每 10 秒一张截图。
- `supervisor_log.txt`：每个连接的起止和交接。
- 每个连接各一份 `freefall_stdout_sN.txt`、`freefall_stderr_sN.txt` 和 `freefall_trace_sN.jsonl`。

`tools/dev/wsl_skydive.sh` 是早期的单连接版本，不录屏也不交接。

WSL 里需要的包：`xvfb x11-utils x11-apps imagemagick ffmpeg x11vnc novnc python3-websockify libpipewire-0.3-0 libopus0 fonts-noto-cjk google-chrome-stable`。

## 面板上有什么

- 四个画面：
  - **SCENE**：主视角，在机械臂右肩后上方。
  - **WRIST**：装在夹爪前面的相机，往下斜约 37° 看着手指，两根指尖和夹着的零件都在画面中下部（以前只斜 18°，指尖和夹着的轮子在画面下边缘被切掉，见下图）。
  - **SIDE**：从小车左前方低处看，判断高度和轮子有没有推到轴上。
  - **TOP**：俯视。
- 移动：前/后/左/右/上/下，每次 2、10 或 40 mm。方向按机器人自己的坐标：forward 是远离底座，left 是机器人的左边。
- 旋转夹爪 5、15、90°；张开/闭合；STOP；DONE（要点两次确认）。
- 读数：夹爪位置、转角、开合状态（张开 / 夹着东西 / 闭合但是空的）。
- 清单：哪些零件已装上。

![腕部相机：旧角度（左）和新角度（中），右边是正面特写](docs/images/wrist_camera_before_after.png)
- 日志：每一步的结果。BLOCKED 表示碰到东西停下了，OUT OF REACH 表示机械臂够不着或转不到那个角度。
- 键盘快捷键：W/S/A/D 前后左右，R/F 上下（10 mm，按住 Shift 40 mm），Q/E 转 15°，O 张开，C 闭合，空格 STOP。

## 哪些是真实物理，哪些是辅助

真实物理（PhysX）：

- 机械臂关节由 PD 驱动跟随目标，会被桌子、零件、底盘挡住。
- 夹爪靠两根手指的摩擦夹住零件，零件有质量、会滑、会掉。
- 零件之间、零件和底盘之间的碰撞。

辅助，需要说明：

- **卡入**：零件被送到安装位置的公差内（轮子 6 mm、10°；模块 8–10 mm、12°），并且夹爪张开或移开时，零件被锁定到精确的安装位置，之后不再受物理影响。这模拟的是套件“咔哒”一声卡上，并不是真的仿真卡扣。如果松手前 0.3 秒内零件是对准的也算，因为手指一张开零件就开始往下掉。
- **电机轴只有外观没有碰撞**：轮子靠卡入固定，不靠轴支撑。
- **轮子掉到桌面就判负**：没装上、也不在夹爪里的轮子，最低点落到桌垫上（离垫面 2.5 mm 以内），这一局立刻结束，判为失败。轮架底座比垫面高 6 mm，短柱高 30 mm，所以放在那里等着的轮子不算。
- **翻转工装的弹簧和锁**：铰链、推动和翻转是真实物理；“推过 20° 就由弹簧接手、到 88° 锁住”是脚本按角度切换关节驱动参数，模拟过死点弹簧和定位销。
- 按钮动作是在笛卡尔空间里插值、逆解成关节目标再发给 Isaac，不是瞬移。为了让 PD 驱动不滞后，同时发了目标速度（前馈）。

对 Isaac 自带 Franka 模型的三处修改（不改的话机械臂会在某些姿态卡住或乱动）：

- **重力补偿**：每一步加上抵消重力的关节力矩，和真机内部做的一样。
- **关节增益**：改为 2000 / 500 N·m/rad。资产原值是 400 N·m/**度**，约 22918 N·m/rad，误差几毫弧度就会让 87 / 12 N·m 的力矩上限饱和。
- **转子惯量（armature）**：每个关节 0.1 kg·m²，取自 MuJoCo Menagerie 的 Panda 模型。资产里是 0，结果关节 2 接近 0、关节 1 和 3 轴线重合时，PhysX 驱动不动关节 1。

## 记录

每一局在 `runs/<时间>_<任务>_seed<种子>/` 下：

| 文件 | 内容 |
|---|---|
| `meta.json` | 任务、开局摆放 |
| `skydive_prompt.txt` | 给 Skydive 的提示词 |
| `events.jsonl` | 每次按钮、STOP、DONE、零件卡入、轮子掉落、翻转工装状态变化（hold / swing / latched） |
| `trajectory.csv` | 夹爪和每个零件的位置随时间变化 |
| `result.json` | 是否通过、得分、装上几个、按了多少下、多少次 BLOCKED / OUT OF REACH、用时 |
| `start_scene.jpg`, `end_scene.jpg` | 开局和结束画面 |

## 自检

```
C:\isim\env\python.exe tools\isaac_selfcheck.py --tasks one_wheel:0,upright_wheel:0,flip_wheel:0,modules:7,full:0
```

无界面运行，不开网页。`flip_wheel` 还会多存一组车立起来之后的画面（`*_upright_*.png`）。脚本装配器知道每个零件在哪，但只能按面板上的按钮；它把任务做完，说明每个任务用面板的步长确实能完成，卡入和计分也正常。开局和结束的四个画面存到 `previews/`。

不开 Isaac、只测逻辑：`python tools\test_fake.py`（任何装了 numpy、pillow 的 Python 都行）。

## 已知限制

- 腕部相机挂在手上，夹爪转动时画面跟着转。
- 只有一台 Franka 和一套零件，没有螺丝、导线这类更细的装配。
- 上面 20 局都是同一个开局（seed 0）；换开局摆放的结果还没测。
- 卡入是辅助（见上文），测的是看准和对准，不是力控插装。
