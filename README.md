# Driving Lab

一个在 Linux 上运行的固定步长驾驶模拟器。默认使用通用单轨车辆模型和程序生成的椭圆跑道，支持键盘、SDL 手柄、方向盘与独立踏板，也可用 Python 脚本或 CSV 输入方向、油门和制动。

## 开始驾驶

安装 Nix 包后，在应用菜单打开 **Driving Lab**。从源码启动可运行 `./run`。

1. 首次启动会显示车辆与赛道选择窗口。直接点 **开始驾驶** 即可试驾内置示例。
2. 要添加模型，点 **车辆** 或 **赛道** 旁的 **打开文件夹**，把解压后的内容放入对应目录。也可以放入指向已有模型文件或目录的符号链接。
3. 回到窗口点 **刷新列表**，分别选中一辆车和一条赛道，再点 **开始驾驶**。下次打开会记住上次成功加载的组合。未能识别的目录可在 **查看扫描提示** 中检查原因。

默认的模型目录如下。设置了 `XDG_DATA_HOME` 时，`driving-lab/` 位于该数据目录下。更新程序会沿用同一个模型库。

```text
~/.local/share/driving-lab/
├── cars/
│   ├── coupe.kn5
│   └── roadster/
│       ├── roadster.kn5
│       └── vehicle.json      （可选，Driving Lab 车辆参数）
└── tracks/
    └── club_circuit/
        ├── club_circuit.kn5
        └── ai/fast_lane.ai
```

车辆支持单个静态 KN5 或整车目录。整车目录优先使用 `data/lods.ini` 中 `[LOD_0]` 的 `FILE`，缺少该配置文件时查找与目录同名或唯一的 KN5。`texture/` 可放覆盖贴图。KN5 提供外观，驾驶参数来自可选的 `vehicle.json`，缺省使用内置参数。

每条赛道使用独立目录，包含一个可识别的主 KN5 和 v7 格式的 `ai/fast_lane.ai`。主 KN5 需要有 `AC_START_0` 或 `AC_PIT_0` 起点。当前读取单个主模型；依赖多个 KN5 拼装的场景和多布局赛道尚未支持。

## 操作与脚本

用 **W / S** 加速和刹车，**A / D** 转向，**F** 挂前进挡。使用外设时可以运行 `driving-lab --list-devices` 查看设备，在驾驶窗口按 **F2** 校准轴。

在源码目录中无窗口运行自带的跟线示例：

```sh
./run --headless --controller examples/line_follower.py --seconds 15
```

脚本、CSV 回放、无窗口运行和显式指定模型路径的命令会直接启动。可以继续用 `--mesh` 和 `--track-dir` 指定模型。`--csv` 接受含 `Time`（秒）、`steering_angle_deg`（左正）、`throttle_pct` 和 `brake_pct`（0–100）的文件。按 **F3** 或指定 `--output` 可记录会话。详见 `driving-lab --help`。
