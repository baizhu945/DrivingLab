# Driving Lab

Driving Lab 是适用于 Windows 和 Linux 的固定步长驾驶模拟器。可以用键盘、SDL 手柄、方向盘和独立踏板驾驶，也可以用 Python 或 CSV 重放输入。首次启动可直接试驾内置车辆和椭圆跑道。

## 安装与启动

**Windows 10 / 11（x64）**　在本仓库的 **Releases → Latest** 下载名称以 `-windows-x64-setup.exe` 结尾的安装包并双击。安装完成后，从开始菜单搜索 **Driving Lab**，或双击桌面上的 **DL** 图标。安装包自带 Python、图形界面和运行库，默认安装在 `%LOCALAPPDATA%\Programs\Driving Lab`。要卸载程序，可在 Windows 的「设置 → 应用」中选择 Driving Lab。

**NixOS / Home Manager**　安装本仓库 `default.nix` 提供的包后，在应用菜单搜索 **Driving Lab**，点击 **DL** 图标。使用传统 Home Manager 配置时，若源码目录与配置文件并列，可将 `(pkgs.callPackage ./DrivingLab {})` 加入 `home.packages`，再运行 `home-manager switch`。从源码目录运行 `./run` 也能打开同一个启动器。

## 安装车辆、赛道和 Lua 插件

最方便的做法是在启动器中打开目标文件夹。车辆和赛道各有一个 **打开文件夹** 按钮，插件入口在 **插件** 页。把压缩包解压，按下表放置内容，再点 **刷新**。选择车辆、赛道和起始位置，点击 **开始驾驶**。下次启动会记住上次成功加载的组合。

| 内容 | Windows | Linux（默认） |
|---|---|---|
| 车辆 | `%LOCALAPPDATA%\Driving Lab\cars\` | `~/.local/share/driving-lab/cars/` |
| 赛道 | `%LOCALAPPDATA%\Driving Lab\tracks\` | `~/.local/share/driving-lab/tracks/` |
| Lua 插件 | `%LOCALAPPDATA%\Driving Lab\apps\lua\` | `~/.local/share/driving-lab/apps/lua/` |

Windows 可以把表里的路径粘贴到文件资源管理器地址栏。Linux 若设置了 `XDG_DATA_HOME`，数据根目录为 `$XDG_DATA_HOME/driving-lab/`。程序与用户数据分开存放，更新程序后可以继续使用已有模组。

以下示例从**数据根目录**开始。整车、赛道、插件各占一个子目录，保留模组原有的文件名和内部结构。

```text
cars/
└── roadster/
    ├── roadster.kn5
    ├── data/
    └── sfx/
tracks/
└── club_circuit/
    ├── club_circuit.kn5
    └── ai/fast_lane.ai
apps/
└── lua/
    └── LapDisplay/
        ├── manifest.ini
        └── LapDisplay.lua
```

常见的 AC 模组压缩包带有 `content/cars/`、`content/tracks/` 或 `apps/lua/` 前缀。复制这些目录**里面的模组文件夹**，例如将 `content/cars/roadster/` 复制为 `cars/roadster/`。单个车辆 KN5 也可以直接放在 `cars/` 中。

车辆支持单个静态 KN5 或整车目录。整车目录优先使用 `data/lods.ini` 中 `[LOD_0]` 的 `FILE`，缺少该配置文件时查找与目录同名或唯一的 KN5。`texture/` 可放覆盖贴图。整车目录中可读取的质量、轴距和前轴制动分配等参数用于驾驶模型。`vehicle.json` 可覆盖这些值，其余参数使用模拟器默认值。

每条赛道使用独立目录，包含 KN5 场景和 v7 格式的 `ai/fast_lane.ai`。可选起点取自赛道本身：`AC_PIT_0` 是维修区，`AC_START_0` 是发车线，`AC_HOTLAP_START_0` 是热圈起点。位置和车头朝向均取自对应节点。命令行可用 `--spawn pits`、`--spawn grid` 或 `--spawn hotlap`。若默认布局提供 `models.ini`，程序会合并其中各个 `MODEL_n` 的场景、起点和计时门，包括单独存放在发车区模型里的节点；没有清单时沿用单 KN5 规则。

## 绑定、调校和车内消息

**按键绑定** 页可设置键盘和外设按钮，也可校准方向盘和踏板。

- **绑定方向盘按钮、拨片或旋钮**　选中需要触发的操作，点 **绑定外设按钮**，然后按一次实体按钮、拨动拨片或向所需方向拨动 POV 帽。也可以在对话框内选择设备和具体编号，点 **使用所选输入**。如果方向盘和基座在系统中列为不同的设备，选择实际产生按钮事件的那个设备。保存后重新开始驾驶。
- **让手轮与车内方向盘按度数对应**　在 **校准轴** 中选 **实测左右转角**。先回正，再按提示向右、向左各转 90°，每步保持角度并确认。也可以填写自己能准确测到的参考角度。若油门和制动已正常工作，可取消同时校准踏板。原有轴配置会保留，完成一次新标定并保存后启用按度数映射。
- **已知基座总行程**　也可选 **输入驱动总行程**。填写驱动当前设定的左右端点之间的总角度（例如 900° 表示从中心到任一端约 450°），再按提示采集端点。更改基座驱动的转角设置后需要重新标定。同一份标定可用于不同车辆，达到车模的 `STEER_LOCK` 后，车内方向盘停止继续转动。手柄摇杆仍可使用比例映射。

**车辆调校** 页读取解包的 `data/setup.ini`。模组声明了前轴制动分配或制动力倍率时，可按它规定的范围和步长调整。点保存后，同一辆车下次启动会沿用设置。只含 KN5 或加密物理数据的车辆无法提供这些调校项。

选用含 `data/script.lua` 的车辆时，模拟器在每个物理步调用模组的 `script.update(dt)`。支持的接口包括读取本车踏板、方向、速度和轮胎状态，读取本车 INI，施加各轮电驱扭矩，通过 `ac.setMessage` 在驾驶画面上方显示消息，以及广播数值遥测。四轮扭矩、功率、能耗等消息由本地车辆脚本计算并发送。Extra A / C / D 的用途由模组定义，当前快捷键可在 **按键绑定** 页查看。

脚本遇到不支持的接口时，驾驶画面会显示原因，再使用原生动力模型。`--no-car-script` 可直接选择原生动力。

## 车辆声音

安装车辆时保留模组的 `sfx/` 目录和其中的 `.bank`、`GUIDs.txt`。开始驾驶即可从系统默认音频设备听到这辆车的声音。若使用原版车辆的公共事件映射，程序也会尝试读取已安装游戏的 `content/sfx/GUIDs.txt`。

座舱和车外视角会选择模组对应的声音事件。声层随转速、油门、驱动轮速度和轮胎滑移变化，换挡及受支持的 CSP `ui.MediaPlayer` 提示音也使用本车资源。原生混音器支持常见的 AC 声音库结构、循环与参数曲线；复杂的 FMOD 效果链及空间混响仍有差异。单独的 KN5 没有音轨。

在驾驶页用 **车辆音量** 调整并保存音量，设为 **0%** 即静音。直接启动驾驶窗口时可用 `--volume 0` 到 `--volume 100`。无窗口模拟不打开音频设备。

路缘、草地和砂石的声音取决于各轮接触的路面以及赛道 `surfaces.ini` 中的 `WAV`。护栏碰撞根据法向撞击速度选取音效。程序会查找本机的公共音库，也可以将自己安装中的 `common.bank` 和配套 `GUIDs.txt` 放在数据目录的 `sfx/` 下。车辆音量叠加在各声音通道之上，通道设置可来自库中的 `ac-audio.ini` 或已链接控制配置旁的 `audio.ini`。

## 画面与驾驶条件

驾驶页可以独立选择 **3D 渲染比例**（100%、75%、50%）和 **动态阴影**（高、低、关闭）。例如在 2560×1440 屏幕上选 75% 时，三维场景按 1920×1080 绘制，界面、读数和操作面板仍使用屏幕原有分辨率。可以先试 75% 和低阴影，再按帧率与清晰度调整。命令行对应 `--render-scale 75 --shadows low`。这些设置会随启动器中的选择保存。

使用同一辆车和赛道时，程序会从已链接控制配置旁的 `race.ini` 读取涂装、气温、路温、起步抓地力及风速范围。风速范围取中值以便重复试验。启用暖胎毯时会使用模组声明的起始温度。没有匹配的比赛配置时使用本机模拟器的默认工况和按名称排序的首套涂装。启动相机会读取同目录 `camera_manager.ini`，驾驶舱垂直视场角读取 `camera_onboard.ini`。

车手模型、座舱字体和仪表数据来自本地安装。可以将共享车手 KN5 放入数据目录的 `driver/`，字体放入 `fonts/`。兼容的车辆会使用自身的座姿和转向动画，并按仪表配置显示速度、挡位及车辆脚本提供的数值。日间光照随表面法线、材质和太阳方向变化，附近的车身和赛道物件会投影。

要重放实测天气，可使用 `--conditions conditions.json`。文件中的风分量是世界 X、Z 方向的有效风速，单位 km/h。太阳方向由地面指向太阳。以下示例可用于无风试验。

```json
{"ambient_c": 18, "road_c": 25, "initial_tyre_c": 18, "grip": 1, "tyre_wear_rate": 1,
 "wind_x_kmh": 0, "wind_z_kmh": 0, "air_density_kg_m3": 1.20}
```

数据目录内的 `reference-conditions.json` 还可以保存与一场比赛匹配的局部标定值。它包含 `race_fingerprint` 和 `conditions` 两项。前者由车辆、赛道、天气和光照设置生成，后者与上述 JSON 使用相同字段。更换比赛条件后，程序会自动回到新场次的设置。

## 车辆物理与动画

车辆可以同时使用标准传动系统和 Lua 施加的电机扭矩。若 `engine.ini` 引用的有效曲线在所有转速下均为零，标准发动机驱动扭矩为零，脚本电机仍按各轮指令输出。车辆脚本可以通过共享事件发送数值、布尔值、数组或具名字段表，插件可订阅这些事件核对控制模式和动力输出。

侧滑时，模拟器读取气动图中的 `MAP_YAW_CL`、`MAP_YAW_CD` 和 `MAP_YAW_BALANCE`。车胎声明了 `DCAMBER_LUT` 时，按外倾角与侧向受力方向查询抓地修正。与本地会话匹配时还会读取 `race.ini` 的 `[CAR_0] BALLAST`（千克），作为组合重心处的附加质量。


- 在驾驶舱中，方向盘跟随实际手轮输入。前轮围绕车模的转向枢轴转动，四轮按各自的物理转速滚动或抱死。外部视角也使用相同状态。模型需要提供可识别的独立方向盘和车轮节点；合成单个静态网格的部件无法单独转动。
- 有解包数据时，模拟器读取质量和惯量、悬架硬点、制动容量、轮胎和气动曲线。可识别的转向连杆通过几何关系计算左右轮角。纵向和侧向滑移共用轮胎的附着能力。轮胎模型会读取外倾、负载半径、惯量、胎压与温度参数，分别计算胎面和胎芯温度。缺少参数时使用近似值。
- 赛道有物理网格和 `data/surfaces.ini` 时，每个轮胎在所在路面采样高度、坡度与附着系数。赛道没有可匹配路面时，使用 AI 线高程和默认附着。
- 车辆会与赛道 KN5 中的固定护墙、护栏及实体障碍侧面发生碰撞。`1WALL` 等编号网格即使未在 `surfaces.ini` 定义也会生效。每步会检查车身和车轮经过的区域及高度，斜撞时会保留部分沿墙速度，并根据碰撞部位产生偏航。普通路肩、标线和 AI 边界本身允许驶过。
- 前后轴的载荷转移按轮胎接地点的力和气动力矩计算。声明 `FIN_n` 的车辆还会读取垂直翼面的位置和气动曲线，计算侧滑及转弯时的侧向力和偏航力矩。
- 常规车辆有可用的发动机扭矩曲线和齿比时，前进挡支持自动升降挡。原生模型读取主减速比、限转和换挡时间。电驱模组可以通过车辆脚本独立指定四个车轮的扭矩。

有可用弹簧、减振器、轮毂质量及轮胎刚度数据时，模拟器独立计算四个轮毂的上下运动和车身的升沉、俯仰、侧倾。前后轮先后通过同一条路肩时，各自的接触高度会改变轮载和抓地力；车轮离地时支持力降为零。驾驶舱跟随簧载车身，可动轮毂随各自悬架行程升降。缺少相应数据的车辆沿用准静态载荷模型。

路肩从实体赛道网格取高。支持 CSP Perlin 起伏的材质还会读取赛道声明的参数，保留表面本身的法向。路面材质的力反馈振动参数与物理路面高度分别处理。车模随附的碰撞外壳和碰撞盒可与路肩表面接触，影响车身垂向速度及姿态。严重托底、翻滚、结构损坏、可移动障碍物及完整多刚体悬架仍有近似或未覆盖的部分。

脚本观测可读取 `suspension_active`。动态悬架启用时，`wheel_suspension_travel_m` 表示四轮相对于静态平衡位置的行程（米，压缩为正），`wheel_load_n` 表示各轮法向载荷，`acceleration_body_z_g` 表示底盘参考点沿车身上方的加速度。CSP 插件可以通过 `car.wheels[i].suspensionTravel`、`surfaceSectionIndex` 和 `car.acceleration.y` 读取对应通道；对提供设计长度的悬架，CSP 行程使用该设计零点。

## 驾驶中的 Tyres 面板

左下角按车轮位置显示四条轮胎，上方是前轴。每轮的 **Core** 是胎芯温度，**O / M / I** 分别为胎面外侧、中部和内侧温度，单位为 °C。左轮标签从左到右为 **O / M / I**，右轮为 **I / M / O**。胎压使用 psi，中央显示当前配方的简称。

轮胎块的颜色随当前接地区的温度和配方性能曲线变化，偏冷为蓝色，接近最佳工作温度为绿色，偏热为橙红色。过量滑移时，受影响的车轮显示 **SLIP**；行驶中制动使该轮接近停止转动时显示 **LOCK**。松刹恢复滚动后，抱死提示消退，已加热的胎面会继续散热。

轮胎旁的竖条长度代表剩余寿命，绿色、黄色和红色表示当前磨耗曲线对应的抓地水平。每轮独立累计磨耗。模组的 `WEAR_CURVE` 将虚拟磨耗里程（vKM）换算为抓地倍率，因此有磨合阶段的配方可以在刚开始使用时提高抓地力。若本地会话启用了磨耗倍率，程序会读取匹配场次的 `assists.ini` 中的 `TYRE_WEAR`。可在 `--conditions` 的 JSON 中用 `tyre_wear_rate` 指定倍率，设为 0 可关闭磨耗积累。缺少有效磨耗曲线的轮胎以灰色空条显示，重开会话会换回新胎。

脚本观测的车轮顺序为左前、右前、左后、右后。可读取 `wheel_temperature_c`、`wheel_inside_temperature_c`、`wheel_middle_temperature_c`、`wheel_outside_temperature_c`、`wheel_pressure_psi`、`wheel_virtual_km` 和 `wheel_wear_fraction`。CSP Lua 插件可通过 `car.wheels[i]` 读取对应的 `tyreCoreTemperature`、三区温度、`tyrePressure`、`tyreVirtualKM` 和 `tyreWear`。为兼容原版读数，四个车轮的胎面数值均按 CSP 的 `tyreInsideTemperature`、`tyreMiddleTemperature`、`tyreOutsideTemperature` 顺序从屏幕左向右显示，左右轮上方的内外侧标签相互镜像。

## 操作与脚本

点 **开始驾驶** 后，驾驶画面会以桌面分辨率全屏显示。链接原版配置时会使用上次保存的驾驶视角，否则从追尾视角开始。按 **F1** 循环切换追尾、驾驶舱、车头和俯视视角。在 **按键绑定 → 切换驾驶视角** 可更改快捷键，或绑定方向盘、手柄上的按钮。

用 `driving-lab --windowed` 可进入窗口模式，`--size 1280x720` 可指定窗口大小。用 `--camera cockpit` 可直接从驾驶舱开始。

驾驶页会显示当前的挂挡、制动、油门和模组启动键。使用 Driving Lab 自带绑定时，**W / S** 加速和制动，**A / D** 转向，**F** 选择前进挡。使用外设时可以运行 `driving-lab --list-devices` 查看设备，在驾驶窗口按 **F2** 校准轴。

Windows 会查找当前用户文档目录中的 `Assetto Corsa/cfg/controls.ini`。Linux 可将该文件链接为数据根目录的 `ac-controls.ini`。程序在开始驾驶时读取它，支持方向、踏板、顺序升降挡、Extra 开关、视角和带修饰键的快捷键。X360 模式下还会读取标准手柄按钮。按键绑定页可改动个别键，点 **恢复默认 → 保存** 会重新使用链接配置。链接模式下，**Esc** 暂停，再按 **Esc** 继续，暂停时按 **Enter** 结束会话。

对于要求 R2D 的赛车，从空挡按一次升挡，按住制动并点按模组要求的启动开关；等模组就绪后松开制动再加油。驾驶页会列出对应按键。

在源码目录中无窗口运行自带的跟线示例：

```sh
./run --headless --controller examples/line_follower.py --seconds 15
```

脚本、CSV 回放、无窗口运行和显式指定模型路径的命令会直接启动。可以继续用 `--mesh` 和 `--track-dir` 指定模型。`--csv` 接受含 `Time`（秒）、`steering_angle_deg`（左正）、`throttle_pct` 和 `brake_pct`（0–100）的文件。可选列 `extra_a`、`extra_c`、`extra_d` 用 0 或 1 表示模组开关状态，适用于需要启动握手的车辆。Python 或外部控制器也能发送这三个字段，并从观测的 `script_events` 读取脚本广播。第三方遥测录制由外部插件提供。详见 `driving-lab --help`。

使用 `--spawn recorded` 时，CSV 中的 `position_ac_world_x_m`、`position_ac_world_z_m` 对应 AC 遥测的车模原点。程序会结合 `GRAPHICS_OFFSET`、道路坡度和车头方向换算起始位置。车辆脚本的 `ac.accessCarPhysics().position` 和赛道发车节点使用底盘原点。控制器观测同时提供 `chassis_world_m`，顺序为世界 X、Y、Z。测试会响应 Extra 开关边沿的车辆模组时，可以先在制动状态下切换，再用 `script_events` 核对模组实际回报的模式。

## 安装外部 Lua 插件

在赛前启动器的 **插件** 页打开插件目录，把每个插件的完整文件夹放进数据根目录的 `apps/lua/`，目录结构例如：

```text
apps/lua/
└── LapDisplay/
    ├── manifest.ini
    ├── LapDisplay.lua
    └── helpers.lua
```

点 **刷新** 可查看识别结果和问题提示。每次开始驾驶都会加载已发现的插件；用 **按键绑定 → 显示 / 隐藏插件** 中的快捷键打开面板（独立默认值为 **F3**），有多个窗口时用左右箭头切换。开始、停止和导出均使用插件自己的按钮。收起面板可继续驾驶，插件仍会接收更新。插件文档和输出保存在 `app-data/<插件目录名>/`，可以从启动器打开。支持本车状态、车辆共享事件、本地模块和常用 CSP 窗口控件；不支持的接口会显示诊断。

## 圈速和赛道罚时

依次通过计时门并正向跨过终点后，模拟器记录原始用时、各项罚时、最终用时和有效性。驾驶 HUD 显示当前罚时、上一圈和最佳成绩。赛前的 **圈速记录** 页可按当前车辆和赛道查看记录、逐项罚时和有效圈中的历史最佳。成绩独立保存于用户数据目录的 `laps.sqlite3`。

赛道作者可在 `data/penalties.ini` 声明规则，不需要编写脚本。例如，下列规则对每次离开 AI 线路左右边界的行为罚 3 秒，同一次持续越界只计一次：

```ini
[驶离赛道]
trigger = off_track
seconds = 3
```

也可使用 `trigger = zone` 并提供 `x`、`z`、`radius`（米）和 `seconds`，按车体参考点进入圆形区域计罚。未提供此文件时，模拟器会加载赛道 `extension/ext_config.ini` 已启用的 Lua 规则。兼容层提供车辆位置、碰撞体、轮胎和完成圈回调，支持读取规则发布的 `currentPenaltySeconds`、`lastRawMs`、`lastAdjustedMs` 与 `lastValid`。原始用时和罚时分别保存，最佳成绩采用有效圈的最终用时。没有定义规则的赛道按原始用时计圈。


## 源码目录与测试

| 位置 | 内容 |
|---|---|
| `src/driving_lab/` | 程序入口、模拟会话及平台适配 |
| `src/driving_lab/physics/`、`tracks/` | 车辆、轮胎、路面、碰撞与计时 |
| `src/driving_lab/content/`、`plugins/` | 模组解析与 Lua 运行环境 |
| `src/driving_lab/ui/`、`graphics/`、`inputs/`、`audio/` | 启动器、画面、外设与声音 |
| `src/driving_lab/assets/` | 启动器和安装程序使用的 DL 图标 |
| `test/`、`examples/` | 自动化测试与驾驶输入示例 |
| `packaging/windows/` | Windows 启动程序、运行库打包与安装器构建脚本 |

在源码根目录运行测试：

```sh
nix-shell --run '"$DRIVING_LAB_PYTHON" -m unittest discover -s test'
```

用 Nix 构建 Windows x64 安装包：

```sh
nix-shell packaging/windows/shell.nix --run 'python3 packaging/windows/build.py --output DrivingLab-0.3.1-windows-x64-setup.exe'
```
