# Driving Lab

Driving Lab 是适用于 Windows 和 Linux 的固定步长驾驶模拟器。可以用键盘、SDL 手柄、方向盘和独立踏板驾驶，也可以用 Python 或 CSV 重放输入。首次启动可直接试驾内置车辆和椭圆跑道。

**Windows 快速导航**　[第一次驾驶](#第一次驾驶) · [快捷键](#驾驶快捷键) · [CSV 车手输入](#csv-车手输入) · [安装模组](#安装车辆赛道和-lua-插件) · [方向盘与调校](#绑定调校和车内消息) · [脚本与无窗口运行](#脚本与无窗口运行) · [参数速查](#windows-参数速查) · [常见问题](#windows-常见问题)

## 安装与启动

**Windows 10 / 11（x64）**　在本仓库的 **Releases → Latest** 下载名称以 `-windows-x64-setup.exe` 结尾的安装包并双击。安装完成后，从开始菜单搜索 **Driving Lab**，或双击桌面上的 **DL** 图标。安装包自带 Python、图形界面和运行库，默认安装在 `%LOCALAPPDATA%\Programs\Driving Lab`。要卸载程序，可在 Windows 的「设置 → 应用」中选择 Driving Lab。

**NixOS / Home Manager**　安装本仓库 `default.nix` 提供的包后，在应用菜单搜索 **Driving Lab**，点击 **DL** 图标。使用传统 Home Manager 配置时，若源码目录与配置文件并列，可将 `(pkgs.callPackage ./DrivingLab {})` 加入 `home.packages`，再运行 `home-manager switch`。从源码目录运行 `./run` 也能打开同一个启动器。

### 第一次驾驶

1. 双击 **Driving Lab**，在 **驾驶** 页选 **内置示例车**、**内置椭圆赛道** 和 **发车线**。在 **环境** 页选 **理想**，回到驾驶页。
2. 看一眼驾驶页底部的起步提示。Windows 会尝试读取「文档」里的 `Assetto Corsa\cfg\controls.ini`，已有的 AC 键位或手动绑定可能和下表不同。
3. 点 **开始驾驶**。使用内置键位时，按 **F** 挂前进挡，按住 **W** 加速，用 **A / D** 转向，**S** 制动。挡位显示 **D** 或前进挡数字后，观察车速和油门条是否变化。
4. 对要求 R2D 的车，按驾驶页提示挂前进挡或从空挡升挡，踩住制动，点按车辆规定的启动开关。若车辆使用 Extra A，内置键位为 **Y**。待车内消息确认就绪后，松开制动再加速。

赛前窗口还可以在 **按键绑定** 页设置输入，在 **车辆调校** 页调整当前车辆，在 **插件** 页检查加载情况和输出目录，在 **圈速记录** 页查看当前车辆与赛道的成绩。更换模组后按 **F5** 或点 **刷新列表**。

### 驾驶快捷键

| 操作 | 内置键位 |
|---|---|
| 加速 / 制动 | **W** 或 **↑** / **S**、**↓** 或 **空格** |
| 左转 / 右转 | **A** 或 **←** / **D** 或 **→** |
| 前进挡 / 空挡 / 倒挡 | **F** / **N** / **B** |
| 切换驱动使能 | **E**。看到 `INPUT OFF` 时再按一次 |
| 模组开关 Extra A / C / D | **Y** / **C** / **V**，具体功能由车模定义 |
| 切换视角 | **F1** 或 **Tab**，依次为追尾、驾驶舱、车头、俯视地图 |
| 暂停 / 继续 | **P** |
| 重置车辆 | **R** 从本次起点重开，CSV 回放也会从头开始 |
| 驾驶帮助、显卡与渲染后端 | **H** 打开或收起 |
| 校准方向盘与踏板 | 手动驾驶时按 **F2**，每步按 **Enter** 采集，按 **Esc** 取消 |
| 插件面板 | **F3** 打开或收起，点击面板内的左右箭头切换窗口 |
| 结束驾驶 | 先关闭面板或帮助。内置绑定下按 **Esc** 退出。链接 AC 配置时按 **Esc** 暂停，在暂停界面按 **Enter** 退出或按 **Esc** 继续 |

顺序升降挡可在 **按键绑定** 页单独设置。选择操作，点 **绑定键盘** 或双击该行，按下按键或组合键，再点 **保存**。要重新使用默认配置，点 **恢复默认 → 保存**。**Esc** 和 **F2** 是保留键。

## Windows 命令行

双击快捷方式适合手动驾驶。**CSV 车手输入通过 `DrivingLab.exe --csv` 启动**，0.3.6 的赛前窗口没有 CSV 文件选择按钮。

打开开始菜单，搜索 **PowerShell** 并启动。每次新开 PowerShell 窗口，先执行下面这段，再在同一个窗口运行后续示例。

```powershell
$install = Join-Path $env:LOCALAPPDATA 'Programs\Driving Lab'
$data = Join-Path $env:LOCALAPPDATA 'Driving Lab'
$exe = Join-Path $install 'DrivingLab.exe'
$python = Join-Path $install 'runtime\python.exe'
$start = Join-Path $install 'app\start.py'
```

| 目的 | PowerShell 命令 |
|---|---|
| 打开赛前窗口 | `& $exe` |
| 打开模组和存档目录 | `Invoke-Item $data` |
| 查看全部命令行选项 | `& $python -X utf8 $start --help` |
| 查看方向盘、手柄及轴、按钮数量 | `& $python -X utf8 $start --list-devices` |

`&` 用于执行变量里的程序路径，路径中有空格也可以直接使用。`DrivingLab.exe` 是图形程序。需要查看终端输出、等待模拟完成或检查退出码时，用上表中的随包 Python 和 `app\start.py`，后面接相同的参数。安装包已包含这两个文件。

### CSV 车手输入

**已有 CSV 文件时**，按 **Win + R**，粘贴下面一整行，把末尾的路径换成自己的 CSV，保留引号，按 **Enter**。这会使用内置示例车和椭圆赛道。使用车模和赛道模组时，请看下方的 PowerShell 示例。

```text
"%LOCALAPPDATA%\Programs\Driving Lab\DrivingLab.exe" --csv "D:\Driving Data\lap 01.csv"
```

**先试跑内置车。** 复制整段到刚才的 PowerShell。示例会在临时目录新建一份 CSV，让车辆全油门行驶 1.8 秒，方向盘从 0° 逐渐向左转到 12°。画面上会出现 `Script playback`，结束后窗口自动关闭。把 `$csv` 改成自己的文件路径即可替换输入。

```powershell
$csv = Join-Path $env:TEMP ("driving-lab-" + [guid]::NewGuid() + ".csv")
@'
Time,steering_angle_deg,throttle_pct,brake_pct
0,0,100,0
1.8,12,100,0
'@ | Set-Content -LiteralPath $csv -Encoding ASCII

& $exe --csv $csv --spawn grid --size 1100x720 --weather ideal
```

**使用自己的车和赛道。** 下面的文件名与[模组目录示例](#安装车辆赛道和-lua-插件)对应。先把三个路径换成实际路径。`--mesh` 指向车辆的主 **KN5 文件**，`--track-dir` 指向包含 `ai` 子目录的**赛道文件夹**。

```powershell
$csv = 'D:\Driving Data\lap 01.csv'
$car = Join-Path $data 'cars\roadster\roadster.kn5'
$track = Join-Path $data 'tracks\club_circuit'
& $exe --mesh $car --track-dir $track --csv $csv --spawn grid --camera cockpit --weather ideal
```

指定 `--csv` 会跳过赛前窗口。省略 `--mesh` 或 `--track-dir` 时，对应项目使用内置示例。重现实测路线时，显式指定原来的车、赛道、起点、环境和物理频率。驾驶中仍可切换视角、暂停和重开，方向盘及踏板指令来自 CSV。想切回手动驾驶，结束回放后双击快捷方式。

| CSV 列名 | 数据规则 |
|---|---|
| `Time` | 秒，从非负数开始严格递增，至少两行数据。最后一个时间戳决定回放时长 |
| `steering_angle_deg` | 方向盘角度，单位为度，左正右负，回正为 0 |
| `throttle_pct`、`brake_pct` | 油门和制动各占一列，范围 0–100，填数值，如 `50` 表示 50% |
| `extra_a`、`extra_c`、`extra_d` | 可选，填 0 或 1，在记录时刻切换并保持。需要 R2D 或模式开关时，保留原始制动与开关时序 |
| `position_ac_world_x_m`、`position_ac_world_z_m`、`speed_kmh` | 使用 `--spawn recorded` 时三列都要有。首行 X、Z 提供车模原点，初速由模拟器的复位状态决定 |

用 UTF-8、英文逗号和小数点保存文件，表头大小写按表填写。允许附加遥测列。程序按时间线性插值转角和踏板，默认每秒推进 120 个物理步，CSV 会请求前进挡。轨迹由物理引擎重新计算。`--spawn recorded` 只在起步时采用记录位置。可用 `--heading 90` 指定初始朝向，0° 指向世界 +Z，90° 指向 +X。

**从桌面重复运行同一份输入。** 复制桌面上的 Driving Lab 快捷方式，右键点副本 → **属性 → 快捷方式 → 目标**。保留原有程序路径及引号，在末尾加一个空格，再追加下列参数。按实际情况替换路径。以后双击该副本即可回放。

```text
--csv "D:\Driving Data\lap 01.csv" --mesh "D:\Cars\roadster\roadster.kn5" --track-dir "D:\Tracks\club_circuit" --spawn grid --camera cockpit
```

## 安装车辆、赛道和 Lua 插件

最方便的做法是在启动器中打开目标文件夹。车辆和赛道各有一个 **打开文件夹** 按钮，插件入口在 **插件** 页。把压缩包解压，按下表放置内容，再点 **刷新列表**。选择车辆、赛道和起始位置，点击 **开始驾驶**。下次启动会记住上次成功加载的组合。

| 内容 | Windows | Linux（默认） |
|---|---|---|
| 车辆 | `%LOCALAPPDATA%\Driving Lab\cars\` | `~/.local/share/driving-lab/cars/` |
| 赛道 | `%LOCALAPPDATA%\Driving Lab\tracks\` | `~/.local/share/driving-lab/tracks/` |
| Lua 插件 | `%LOCALAPPDATA%\Driving Lab\apps\lua\` | `~/.local/share/driving-lab/apps/lua/` |

Windows 可以把表里的路径粘贴到文件资源管理器地址栏。按 **Win + R** 输入 `%LOCALAPPDATA%\Driving Lab` 也能打开整个数据目录。Linux 若设置了 `XDG_DATA_HOME`，数据根目录为 `$XDG_DATA_HOME/driving-lab/`。程序与用户数据分开存放，更新程序后可以继续使用已有模组。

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

- **手柄**　使用 SDL 识别的标准手柄时，左摇杆左右转向，右扳机加速，左扳机制动。内置映射中，Y / △ 选前进挡，B / ○ 选空挡，LB 选倒挡，A / × 切换驱动使能。已导入的 AC 键位和自定义绑定优先。
- **绑定方向盘按钮、拨片或旋钮**　选中需要触发的操作，点 **绑定外设按钮**，然后按一次实体按钮、拨动拨片或向所需方向拨动 POV 帽。也可以在对话框内选择设备和具体编号，点 **使用所选输入**。如果方向盘和基座在系统中列为不同的设备，选择实际产生按钮事件的那个设备。保存后重新开始驾驶。
- **让手轮与车内方向盘按度数对应**　在 **校准轴** 中选 **实测左右转角**。先回正，再按提示向右、向左各转 90°，每步保持角度并确认。也可以填写自己能准确测到的参考角度。若油门和制动已正常工作，可取消同时校准踏板。原有轴配置会保留，完成一次新标定并保存后启用按度数映射。
- **已知基座总行程**　也可选 **输入驱动总行程**。填写驱动当前设定的左右端点之间的总角度（例如 900° 表示从中心到任一端约 450°），再按提示采集端点。更改基座驱动的转角设置后需要重新标定。同一份标定可用于不同车辆，达到车模的 `STEER_LOCK` 后，车内方向盘停止继续转动。手柄摇杆仍可使用比例映射。

**同时校准踏板和方向盘**　进入 **校准轴**，勾选 **同时校准油门和制动**。先回正并松开双踏板，再依次采集向右、向左、只踩满油门、松开油门后只踩满制动。每一步保持位置并点 **采集当前位置**，最后点 **保存**。驾驶窗口的 **F2** 快速校准使用左右各 90°，按 **Enter** 确认每一步，完成后自动保存。

Windows 会查找当前用户文档目录中的 `Assetto Corsa\cfg\controls.ini`。Linux 可将该文件链接为数据根目录的 `ac-controls.ini`。程序会读取转向、踏板、顺序升降挡、Extra 开关、视角和带修饰键的键盘绑定。X360 模式下还会读取标准手柄按钮。方向盘轴和独立踏板请在 Driving Lab 中校准。

**车辆调校** 页读取解包的 `data/setup.ini`。模组声明了前轴制动分配或制动力倍率时，可按它规定的范围和步长调整。例如前轴制动分配允许 70% 时，在对应栏填 `70`，点 **保存调校**，下次从启动器选择该车会沿用设置。要撤销，点 **恢复车辆默认值 → 保存调校**。只含 KN5 或加密物理数据的车辆无法提供这些调校项。

命令行直接回放会跳过启动器的调校页。若要复现 70% 的前轴制动分配，可将 `{"brake_front_fraction": 0.70}` 保存为 UTF-8 编码的 JSON 文件，给回放命令追加 `--vehicle-config "D:\Driving Data\vehicle.json"`。这里填写 0–1 的比例，界面中填写百分数。

选用含 `data/script.lua` 的车辆时，模拟器在每个物理步调用模组的 `script.update(dt)`。支持的接口包括读取本车踏板、方向、速度和轮胎状态，读取本车 INI，施加各轮电驱扭矩，通过 `ac.setMessage` 在驾驶画面上方显示消息，以及广播数值遥测。四轮扭矩、功率、能耗等消息由本地车辆脚本计算并发送。Extra A / C / D 的用途由模组定义，当前快捷键可在 **按键绑定** 页查看。

脚本遇到不支持的接口时，驾驶画面会显示原因，再使用原生动力模型。`--no-car-script` 可直接选择原生动力。

## 车辆声音

安装车辆时保留模组的 `sfx/` 目录和其中的 `.bank`、`GUIDs.txt`。开始驾驶即可从系统默认音频设备听到这辆车的声音。若使用原版车辆的公共事件映射，程序也会尝试读取已安装游戏的 `content/sfx/GUIDs.txt`。

座舱和车外视角会选择模组对应的声音事件。声层随转速、油门、驱动轮速度和轮胎滑移变化，换挡及受支持的 CSP `ui.MediaPlayer` 提示音也使用本车资源。原生混音器支持常见的 AC 声音库结构、循环与参数曲线；复杂的 FMOD 效果链及空间混响仍有差异。单独的 KN5 没有音轨。

在驾驶页用 **车辆音量** 调整并保存音量，设为 **0%** 即静音。直接启动驾驶窗口时可用 `--volume 0` 到 `--volume 100`。无窗口模拟不打开音频设备。

路缘、草地和砂石的声音取决于各轮接触的路面以及赛道 `surfaces.ini` 中的 `WAV`。护栏碰撞根据法向撞击速度选取音效。程序会查找本机的公共音库，也可以将自己安装中的 `common.bank` 和配套 `GUIDs.txt` 放在数据目录的 `sfx/` 下。车辆音量叠加在各声音通道之上，通道设置可来自库中的 `ac-audio.ini` 或已链接控制配置旁的 `audio.ini`。

## 画面与驾驶条件

驾驶页可以独立选择 **3D 渲染比例**（100%、75%、50%）和 **动态阴影**（高、低、关闭）。例如在 2560×1440 屏幕上选 75% 时，三维场景按 1920×1080 绘制，界面、读数和操作面板仍使用屏幕原有分辨率。可以先试 75% 和低阴影，再按帧率与清晰度调整。命令行对应 `--render-scale 75 --shadows low`。这些设置会随启动器中的选择保存。

Windows 和 Linux 默认使用原生 **Vulkan 1.3** 渲染驾驶画面，显卡驱动需要支持动态渲染和窗口呈现。安装包已包含编译好的着色器。驾驶中打开「Controls」（默认 **H**）可以查看当前渲染后端、显卡名称和车手动画的计算方式。

Vulkan 初始化失败时，程序会报告错误。旧显卡可手动启用 OpenGL 兼容模式。Windows 用户在快捷方式的「目标」末尾追加空格和 `--renderer opengl`，Linux 用户运行 `driving-lab --renderer opengl`。调用图形回放时也可设置环境变量 `DRIVING_LAB_RENDERER`，取值为 `vulkan` 或 `opengl`，命令行参数优先。

Windows 和 Nix 构建会编译赛道绘制、路面采样和底盘离地检查用的 C 库。驾驶舱视角会跳过视野外的固定车身三角形。车辆投影使用独立的简化索引，透明裁切材质保留原始几何。可见车身与物理碰撞各自使用原有模型。

在启动器的 **环境** 页选择本次驾驶的条件。开始驾驶后，设置也会用于重新开始，并随上次选择保存。

- **理想** 使用 26 °C 气温、36 °C 路温和 0 km/h 风速。
- **自定义** 可分别填写气温、路温、风速和风向。路温可以按固定晴天的气温关系估算，也可以填入原版实际读到的路温。风向以赛道坐标为准，0° 吹向 −Z，90° 吹向 +X。风速按 AC 天气面板填写，模拟使用实测标定得到的 44% 恒定等效风速。
- **沿用匹配的 AC 会话** 从本地 `race.ini` 读取气温、路温与风向，取风速范围的中值。没有匹配的车辆与赛道时，使用理想环境。

气温通过空气密度影响气动阻力和下压力。风改变车辆相对空气的速度和方向。气温与路温也影响轮胎热交换，冷胎从气温开始。匹配的 AC 会话启用暖胎毯时，使用车辆声明的起始胎温。

命令行可用 `--weather ideal` 选择理想环境，或用 `--weather custom --ambient-temperature 32 --road-temperature 36 --wind-speed 20 --wind-direction 90` 指定自定义环境。仅指定温度或风参数时视为自定义。使用脚本直接启动而未指定环境时，沿用该入口原有的条件加载规则。

匹配的 `race.ini` 也用于读取涂装和起步抓地力。没有匹配涂装时使用按名称排序的首套涂装。启动相机会读取同目录 `camera_manager.ini`，驾驶舱垂直视场角读取 `camera_onboard.ini`。

车手模型、座舱字体和仪表数据来自本地安装。可以将共享车手 KN5 放入数据目录的 `driver/`，字体放入 `fonts/`。兼容的车辆会使用自身的座姿和转向动画，并按仪表配置显示速度、挡位及车辆脚本提供的数值。日间光照随表面法线、材质和太阳方向变化，附近的车身和赛道物件会投影。

要重放实测天气，可使用 `--conditions conditions.json`。文件中的风分量是世界 X、Z 方向直接生效的有效风速，单位 km/h。太阳方向由地面指向太阳。以下示例可用于无风试验。

```json
{"ambient_c": 18, "road_c": 25, "initial_tyre_c": 18, "grip": 1, "tyre_wear_rate": 1,
 "wind_x_kmh": 0, "wind_z_kmh": 0, "air_density_kg_m3": 1.20}
```

数据目录内的 `reference-conditions.json` 还可以保存与一场比赛匹配的局部标定值。它包含 `race_fingerprint` 和 `conditions` 两项。前者由车辆、赛道、天气和光照设置生成，后者与上述 JSON 使用相同字段。需要保存多个场次时，可在数据目录的 `reference-conditions/` 中用各自的 `<race_fingerprint>.json` 存放相同格式的文件。程序优先读取当前场次的文件，换车、换赛道或改变天气后会重新匹配。这里的风速应填写对车辆实际生效的水平风速（km/h）；比赛界面的天气风速可能与翼面感受到的气流有差异。

数据目录中的 `track-atmosphere.json` 可为赛道定义海拔，例如 `{"example_circuit":{"altitude_m":150}}`。程序用海拔与当前气温计算空气密度。也可用 `air_pressure_pa` 直接指定赛道处的等效干空气压力（Pa）。默认从匹配会话的实测密度推算，缺少实测值时采用海平面标准气压。`--conditions` 可直接指定实测密度。

## 车辆物理与动画

车辆可以同时使用标准传动系统和 Lua 施加的电机扭矩。若 `engine.ini` 引用的有效曲线在所有转速下均为零，标准发动机驱动扭矩为零，脚本电机仍按各轮指令输出。车辆脚本可以通过共享事件发送数值、布尔值、数组或具名字段表，插件可订阅这些事件核对控制模式和动力输出。

带二维气动图的翼面以水平相对气流总速度计算动压，大侧偏时横向来流仍会贡献下压力。若模组定义 `DRAG_OFFSET`，阻力的作用高度会改变前后轴和左右轮的载荷，偏置作用点也会产生偏航力矩。支持以常值表定义的纵向阻力偏移 `DRAG_OFFSET_Z`。侧滑时，模拟器读取气动图中的 `MAP_YAW_CL`、`MAP_YAW_CD` 和 `MAP_YAW_BALANCE`。车胎声明了 `DCAMBER_LUT` 时，按外倾角与侧向受力方向查询抓地修正。与本地会话匹配时还会读取 `race.ini` 的 `[CAR_0] BALLAST`（千克），作为组合重心处的附加质量。


- 在驾驶舱中，方向盘跟随实际手轮输入。前轮围绕车模的转向枢轴转动，四轮按各自的物理转速滚动或抱死。外部视角也使用相同状态。模型需要提供可识别的独立方向盘和车轮节点；合成单个静态网格的部件无法单独转动。
- 有解包数据时，模拟器读取质量和惯量、悬架硬点、制动容量、轮胎和气动曲线。可识别的转向连杆通过几何关系计算左右轮角。纵向和侧向滑移共用轮胎的附着能力。轮胎模型会读取外倾、负载半径、惯量、胎压与温度参数，分别计算胎面和胎芯温度。偏离理想胎压时，抓地倍率按模组的压力灵敏度和胎压差的倒数关系变化。缺少参数时使用近似值。
- 赛道有物理网格和 `data/surfaces.ini` 时，每个轮胎在所在路面采样高度、坡度与附着系数。赛道没有可匹配路面时，使用 AI 线高程和默认附着。
- 车辆会与赛道 KN5 中的固定护墙、护栏及实体障碍侧面发生碰撞。`1WALL` 等编号网格即使未在 `surfaces.ini` 定义也会生效。每步会检查车身和车轮经过的区域及高度，斜撞时会保留部分沿墙速度，并根据碰撞部位产生偏航。普通路肩、标线和 AI 边界本身允许驶过。
- 前后轴的载荷转移按轮胎接地点的力和气动力矩计算。声明 `FIN_n` 的车辆还会读取垂直翼面的位置和气动曲线，计算侧滑及转弯时的侧向力和偏航力矩。
- 常规车辆有可用的发动机扭矩曲线和齿比时，前进挡支持自动升降挡。原生模型读取主减速比、限转和换挡时间。电驱模组可以通过车辆脚本独立指定四个车轮的扭矩。

有可用弹簧、减振器、轮毂质量及轮胎刚度数据时，模拟器独立计算四个轮毂的上下运动和车身的升沉、俯仰、侧倾。前后轮先后通过同一条路肩时，各自的接触高度会改变轮载和抓地力；车轮离地时支持力降为零。对能从硬点解析运动的 COSMIC 悬架，模型会计算轮跳引起的外倾变化及接地点横向、纵向移动造成的载荷转移。带扭转铰的副车架按连杆几何传递侧向力。制动时，轮端卡钳的反作用和胎面滑移的建立过程也会影响轮载。驾驶舱跟随簧载车身，可动轮毂随各自悬架行程升降。缺少相应数据的车辆沿用准静态载荷模型。

路肩从实体赛道网格取高。支持 CSP Perlin 起伏的材质还会读取赛道声明的参数，保留表面本身的法向。路面材质的力反馈振动参数与物理路面高度分别处理。车模随附的碰撞外壳和碰撞盒可与路肩表面接触，影响车身垂向速度及姿态。严重托底、翻滚、结构损坏、可移动障碍物及完整多刚体悬架仍有近似或未覆盖的部分。

脚本观测可读取 `suspension_active`。动态悬架启用时，`wheel_suspension_travel_m` 表示四轮相对于静态平衡位置的行程（米，压缩为正），`wheel_load_n` 表示各轮法向载荷，`acceleration_body_z_g` 表示底盘参考点沿车身上方的加速度。CSP 插件可以通过 `car.wheels[i].suspensionTravel`、`surfaceSectionIndex` 和 `car.acceleration.y` 读取对应通道；对提供设计长度的悬架，CSP 行程使用该设计零点。

## 驾驶中的 Tyres 面板

左下角按车轮位置显示四条轮胎，上方是前轴。每轮的 **Core** 是胎芯温度，**O / M / I** 分别为胎面外侧、中部和内侧温度，单位为 °C。左轮标签从左到右为 **O / M / I**，右轮为 **I / M / O**。胎压使用 psi，中央显示当前配方的简称。

轮胎块的颜色随当前接地区的温度和配方性能曲线变化，偏冷为蓝色，接近最佳工作温度为绿色，偏热为橙红色。过量滑移时，受影响的车轮显示 **SLIP**；行驶中制动使该轮接近停止转动时显示 **LOCK**。松刹恢复滚动后，抱死提示消退，已加热的胎面会继续散热。

轮胎旁的竖条长度代表剩余寿命，绿色、黄色和红色表示当前磨耗曲线对应的抓地水平。每轮独立累计磨耗。模组的 `WEAR_CURVE` 将虚拟磨耗里程（vKM）换算为抓地倍率，因此有磨合阶段的配方可以在刚开始使用时提高抓地力。若本地会话启用了磨耗倍率，程序会读取匹配场次的 `assists.ini` 中的 `TYRE_WEAR`。可在 `--conditions` 的 JSON 中用 `tyre_wear_rate` 指定倍率，设为 0 可关闭磨耗积累。缺少有效磨耗曲线的轮胎以灰色空条显示，重开会话会换回新胎。

脚本观测的车轮顺序为左前、右前、左后、右后。可读取 `wheel_temperature_c`、`wheel_inside_temperature_c`、`wheel_middle_temperature_c`、`wheel_outside_temperature_c`、`wheel_pressure_psi`、`wheel_virtual_km` 和 `wheel_wear_fraction`。CSP Lua 插件可通过 `car.wheels[i]` 读取对应的 `tyreCoreTemperature`、三区温度、`tyrePressure`、`tyreVirtualKM` 和 `tyreWear`。为兼容原版读数，四个车轮的胎面数值均按 CSP 的 `tyreInsideTemperature`、`tyreMiddleTemperature`、`tyreOutsideTemperature` 顺序从屏幕左向右显示，左右轮上方的内外侧标签相互镜像。

## 脚本与无窗口运行

Windows 示例沿用[前面定义的 PowerShell 变量](#windows-命令行)。`--csv`、`--controller`、`--external` 三种车手输入每次选一种。它们都能搭配 `--mesh` 和 `--track-dir`，也能直接使用内置车辆与赛道。

### Python 车手

安装包的 `examples\line_follower.py` 是一个完整示例。下面的命令让内置车沿赛道行驶 15 秒。

```powershell
$driver = Join-Path $install 'examples\line_follower.py'
& $exe --controller $driver --seconds 15 --camera chase --size 1280x720
```

要编写自己的车手，把示例复制到自己的工作目录，修改 `control(t, state)`，再把 `$driver` 指向副本。程序在每个物理步开始时传入仿真秒数 `t` 和当前观测字典 `state`。以下最小示例会先直线加速，再制动。

```python
def control(t, state):
    return {
        "steer_deg": 0.0,
        "throttle": 0.5 if t < 3 else 0.0,
        "brake": 0.0 if t < 3 else 0.6,
        "gear": 1,
    }
```

`steer_deg` 是左正右负的方向盘角度。**Python 和外部车手的踏板范围为 0–1，CSV 为 0–100。** `gear` 取 `1` 前进、`0` 空挡、`-1` 倒挡。可以同时返回 `enabled` 和 `extra_a`、`extra_c`、`extra_d`。控制器可读取 `state["speed_kmh"]`、`state["progress"]`、`state["wheel_load_n"]` 等字段，车辆脚本的共享事件在 `script_events` 中。完整接口见仓库的 `CONTRIBUTING.md`。

### 无窗口批量运行

`--headless` 关闭图形和声音输出，按固定物理步推进。CSV 默认跑到最后一个时间戳。使用 Python 或外部车手时还要给出 `--seconds`。在 PowerShell 中运行下面的示例，命令结束后 `$LASTEXITCODE` 为 `0` 表示程序正常退出。

```powershell
$driver = Join-Path $install 'examples\line_follower.py'
& $python -X utf8 $start --headless --controller $driver --seconds 15 --hz 120
$LASTEXITCODE
```

若已在[CSV 示例](#csv-车手输入)中设置 `$csv`，可用 `& $python -X utf8 $start --headless --csv $csv --weather ideal`。无窗口运行也会执行车辆脚本和赛道规则。完成计时圈后可在 **圈速记录** 页查看成绩。若要保存逐步遥测，可由控制器写入文件，或使用支持相应运行方式的插件。

### 外部进程车手

`--external` 接受一整条启动命令。车手从标准输入逐行读取 JSON，每行包含 `t` 和 `observation`，再向标准输出写入一行与 Python 车手返回值相同的 JSON 对象，并立即刷新缓冲区。每步响应限时 10 秒，调试日志写入标准错误。示例见安装目录中的 `examples\stdio_driver.py`。

以下示例使用 Windows 上单独安装的 Python 3 启动器 `py` 运行外部进程。先执行 `py -3 --version` 确认它可用。若只使用随包 Python，前面的 `--controller` 示例可直接运行。

```powershell
Push-Location $install
try {
    & $python -X utf8 $start --headless --external 'py -3 -u examples\stdio_driver.py' --seconds 15
} finally {
    Pop-Location
}
```

Linux 用户可在源码目录中无窗口运行同一个跟线示例。安装后用 `driving-lab` 代替 `./run`，参数和 Windows 版本一致。

```sh
./run --headless --controller examples/line_follower.py --seconds 15
```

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

点 **刷新列表** 可查看识别结果和问题提示。每次开始驾驶都会加载已发现的插件。用 **按键绑定 → 显示 / 隐藏插件** 中的快捷键打开面板（内置键位为 **F3**），有多个窗口时点击左右箭头切换。开始、停止和导出均使用插件自己的按钮。收起面板可继续驾驶，插件仍会接收更新。插件文档和输出保存在 `app-data/<插件目录名>/`，可以从启动器的 **插件 → 打开输出目录** 查看。支持本车状态、车辆共享事件、本地模块和常用 CSP 窗口控件，不支持的接口会显示诊断。

## 圈速和赛道罚时

依次通过计时门并正向跨过终点后，模拟器记录原始用时、各项罚时、最终用时和有效性。驾驶 HUD 显示当前罚时、上一圈和最佳成绩。赛前的 **圈速记录** 页可按当前车辆和赛道查看记录、逐项罚时和有效圈中的历史最佳。成绩独立保存于用户数据目录的 `laps.sqlite3`。

赛道作者可在 `data/penalties.ini` 声明规则，不需要编写脚本。例如，下列规则对每次离开 AI 线路左右边界的行为罚 3 秒，同一次持续越界只计一次：

```ini
[驶离赛道]
trigger = off_track
seconds = 3
```

也可使用 `trigger = zone` 并提供 `x`、`z`、`radius`（米）和 `seconds`，按车体参考点进入圆形区域计罚。未提供此文件时，模拟器会加载赛道 `extension/ext_config.ini` 已启用的 Lua 规则。兼容层提供车辆位置、碰撞体、轮胎和完成圈回调，支持读取规则发布的 `currentPenaltySeconds`、`lastRawMs`、`lastAdjustedMs` 与 `lastValid`。原始用时和罚时分别保存，最佳成绩采用有效圈的最终用时。没有定义规则的赛道按原始用时计圈。

## Windows 参数速查

先按 [Windows 命令行](#windows-命令行) 设置变量。手动试驾可用 `& $exe --windowed --camera cockpit` 打开赛前选择界面，点 **开始驾驶** 后进入窗口化驾驶舱。默认驾驶画面为桌面分辨率全屏。

传入车手输入、模型路径、`--ui-frames` 或 `--screenshot` 会直接进入模拟。下例使用内置车，在第 120 个渲染帧保存一张 PNG 并退出。要截取自己的车和赛道，额外传入 `--mesh` 和 `--track-dir`。

```powershell
$shot = Join-Path $env:TEMP ("driving-lab-" + [guid]::NewGuid() + ".png")
& $python -X utf8 $start --size 1280x720 --camera chase --ui-frames 120 --screenshot $shot
if ($LASTEXITCODE -eq 0) { Invoke-Item $shot }
```

| 功能 | 参数与用途 |
|---|---|
| 车辆与赛道 | `--mesh` 指定主 KN5，`--track-dir` 指定赛道目录，`--textures` 指定覆盖贴图目录，`--vehicle-config` 指定车辆参数 JSON |
| 起点和朝向 | `--spawn` 取 `track`（自动）、`grid`、`pits`、`hotlap` 或 `recorded`。`--heading` 以度覆盖起始朝向 |
| 驾驶方式 | `--csv` 选择 CSV，`--controller` 选择 Python 文件，`--external` 指定外部车手命令。`--no-car-script` 关闭车模 Lua 动力脚本 |
| 时间 | `--hz` 设物理频率，范围 50–1000，默认 120。`--seconds` 设正数仿真秒数。`--headless` 运行无窗口模拟 |
| 窗口和视角 | `--windowed` 使用窗口，`--size 1280x720` 指定窗口大小。`--camera` 取 `chase`、`cockpit`、`nose` 或 `map` |
| 图像 | `--renderer` 取 `vulkan` 或 `opengl`。`--render-scale` 取 `100`、`75` 或 `50`。`--shadows` 取 `high`、`low` 或 `off` |
| 帧率和音量 | `--fps` 限制渲染帧率，范围 1–360，默认 60。`--volume` 取 0–100，0 为静音 |
| 截图 | `--ui-frames` 指定渲染帧数上限。`--screenshot` 指定最后一帧的 PNG 路径，适用于有窗口运行 |
| 环境 | `--weather` 取 `ideal`、`import` 或 `custom`。自定义参数为 `--ambient-temperature`、`--road-temperature`、`--wind-speed`、`--wind-direction`。使用 `--conditions` 载入 JSON 快照时，省略其他天气参数 |
| 外设 | `--list-devices` 列出设备并退出，`--controls` 指定按键及轴配置 JSON，`--axis` 和 `--button` 可重复使用 |

**手动指定外设**　先用 `& $python -X utf8 $start --list-devices` 查看设备编号。以下示例假定方向盘是设备 0，踏板是设备 1。请根据实际设备、轴号、按钮号和原始读数修改。

```powershell
& $exe --axis 'steer=0:0:32767:-32768:0.02:0:450' --axis 'throttle=1:0:-32768:32767' --axis 'brake=1:1:-32768:32767' --button 'shift_up=0:5' --button 'camera=0:hat0.1'
```

- `--axis` 的格式是 `操作=设备:轴号:端点一:端点二[:死区[:中心[:单侧参考角]]]`。`steer` 的端点顺序为右、左，`throttle` 和 `brake` 为松开、踩满。原始值范围是 −32768 到 32767。示例中的 `450` 表示从中心到采样端点的角度。
- `--button` 的格式是 `操作=设备:按钮号`。例如 `shift_up=0:5` 把设备 0 的 5 号按钮绑定为升挡，`camera=0:hat0.1` 将第一个 POV 帽的向上方向绑定为切换视角。设备、轴和按钮从 0 编号。

## Windows 常见问题

| 现象 | 操作 |
|---|---|
| 双击后找不到 CSV 入口 | 按 [CSV 车手输入](#csv-车手输入) 的示例使用 `--csv`，或给快捷方式副本追加回放参数 |
| 回放窗口很快关闭 | 检查 `Time` 的单位和最后一个时间戳。要查看错误，在 PowerShell 运行 `& $python -X utf8 $start --csv $csv` |
| 读不到 CSV 或踏板几乎没反应 | 核对四个必填列的拼写、英文逗号、时间顺序和小数点。满油门应填 `100`，数值 `1` 代表 1% |
| 回放用了示例车或示例赛道 | 在同一条命令里补齐 `--mesh`、`--track-dir` 和需要的 `--spawn`。命令行回放直接使用指定资源 |
| 手动驾驶有油门但车不动 | 检查挡位、`INPUT ON` 和车模的 R2D 提示。导入 AC 配置后，在 **按键绑定** 页确认升挡和 Extra 开关 |
| 找不到模组或可用起点 | 检查目录层级、主 KN5、`ai\fast_lane.ai` 与起点节点。按 **F5** 后打开 **查看扫描提示**。命令行可先用 `--spawn track` 自动选择 |
| Vulkan 初始化失败 | 确认驱动支持 Vulkan 1.3，或用 `& $exe --renderer opengl` 进入兼容模式 |
| 想迁移或备份 | 退出程序，复制 `%LOCALAPPDATA%\Driving Lab`。其中 `controls.json` 保存绑定，`selection.json` 保存上次选择，`setups\` 保存调校，`app-data\` 保存插件数据，`laps.sqlite3` 保存圈速。外部 CSV 和链接的 AC 配置另行保留 |

## 源码目录与测试

| 位置 | 内容 |
|---|---|
| `src/driving_lab/` | 程序入口、模拟会话及平台适配 |
| `src/driving_lab/physics/`、`tracks/` | 车辆、轮胎、路面、碰撞与计时 |
| `src/driving_lab/content/`、`plugins/` | 模组解析与 Lua 运行环境 |
| `src/driving_lab/ui/`、`graphics/`、`inputs/`、`audio/` | 启动器、画面、外设与声音 |
| `src/driving_lab/assets/` | 启动器和安装程序使用的 DL 图标 |
| `native/vulkan/` | 原生 Vulkan 渲染器、着色器和跨平台构建配置 |
| `test/`、`examples/` | 自动化测试与驾驶输入示例 |
| `packaging/windows/` | Windows 启动程序、运行库打包与安装器构建脚本 |

在源码根目录运行测试：

```sh
nix-shell --run '"$DRIVING_LAB_PYTHON" -m unittest discover -s test'
```

用 Nix 构建 Windows x64 安装包：

```sh
nix-shell packaging/windows/shell.nix --run 'python3 packaging/windows/build.py'
```
