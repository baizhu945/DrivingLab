# Driving Lab

一个在 Linux 上运行的固定步长驾驶模拟器。默认使用通用单轨车辆模型和程序生成的椭圆跑道，支持键盘、SDL 手柄、方向盘与独立踏板，也可用 Python 脚本或 CSV 输入方向、油门和制动。

在安装了 Nix 的机器上运行：

```sh
./run
```

用 **W / S** 加速和刹车，**A / D** 转向，**F** 挂前进挡。使用外设时，先用 `./run --list-devices` 查看设备，在窗口中按 **F2** 校准轴。

无窗口运行自带的跟线示例：

```sh
./run --headless --controller examples/line_follower.py --seconds 15
```

用 `--mesh` 和 `--track-dir` 可从仓库外读取自己的静态 KN5 模型和带 AI 线的赛道。用 `--csv` 可回放含 `Time`（秒）、`steering_angle_deg`（左正）、`throttle_pct` 和 `brake_pct`（0–100）的本地文件。默认不开启记录；按 **F3** 或指定 `--output` 可保存新会话。详见 `./run --help`。
