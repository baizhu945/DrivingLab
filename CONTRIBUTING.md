# 贡献指南 · Laptime 依赖的模拟接口

Laptime 是 Driving Lab 的下游圈速优化器。它直接导入发行包中的 Python 模块，在独立工作进程里逐步驾驶车辆，按原生罚后圈速选择轨迹，再把保存的 CSV 交回模拟器复核。下面列出 Driving Lab 0.3.3 中这条调用链实际使用的接口。审查重构时，除了导入路径和字段名，还要核对时间步、单位、坐标原点和轮序。这些约定变化时，程序可能仍然能跑完一圈，却给出错误的成绩。

## 1. 会话与固定步长

- **创建。** `driving_lab.main.Simulation(args)` 接受带属性的参数对象。下游传入 `track_dir`、`mesh`、`hz=120`、`headless`、`spawn="grid"`、`library_root`、`conditions`、`seconds`，以及允许取 `None` 的 `textures`、`vehicle_config`、`csv`、`controller`、`external`、`heading`。启用车辆脚本时传 `no_car_script=False`。每个工作进程可以指定自己的 `library_root`，无窗口运行也要加载物理路面、碰撞、车辆 ECU 和赛道规则。
- **复位与推进。** 构造完成即可读取 `sim.observation`。同一个实例可以反复 `reset()`，从相同发车位置、车辆初态和条件快照开始，重置轮胎、车辆脚本、计时和罚时状态。`tick` 从 0 开始，`dt = 1 / hz`，单位为秒。对尚在运行的会话，每次 `step(command)` 推进一个物理步，返回该步结束后的观测。返回值与 `sim.observation` 指向同一个可写字典，下游写入的逐轮诊断要能被下一步驾驶器读到。
- **生命周期。** 下游读取 `sim.args`、`car_dir`、`track`、`vehicle`、`timing`、`car_script`、`script_error`，会在工作进程中替换或清空 `sim.csv`，并按输入时长调整以物理步计的 `sim.limit`。`sim.finished` 表示会话达到运行终点，完成计时圈由 `lap` 和 `last_lap` 表达。退出时保留 `sim.close()` 和 `sim.vehicle.close()` 两个调用。
- **图形回放。** `driving_lab.ui.native_ui.run_ui(sim, args)` 接收已创建的会话。Laptime 的回放子类重写 `reset()`、`control_at_time()` 和 `step(command)`，在终点保持画面并允许重新播放。界面应调用传入实例的这些方法，渲染帧率可以独立于物理步长。无窗口评估与图形回放应能重现同一输入。[会话实现](src/driving_lab/main.py) · [图形回放循环](src/driving_lab/ui/native_ui.py)

## 2. 驾驶输入、CSV 与 ECU

| 接口 | 调用方依赖的约定 |
| --- | --- |
| Python 控制器 | `--controller` 按文件加载 `control(t, state)`。`t` 是当前仿真秒数，返回字典含 `steer_deg`、`throttle`、`brake`，可带 `gear`、`enabled`、`extra_a`、`extra_c`、`extra_d`。转向是左转为正的**方向盘角度**，单位为度。两个踏板各用 0–1。Laptime 在生成输入时负责油门与制动互斥。 |
| CSV 输入 | `driving_lab.inputs.controls.CSVDriver(path)` 和 `--csv` 按列名读取 `Time`、`steering_angle_deg`、`throttle_pct`、`brake_pct`。时间为严格递增的非负秒数，踏板为 0–100%。额外遥测列可共存。保留 `rows` 中前四项的上述顺序、时间序列 `ts`、末个时间戳 `duration`、`sample(t)` 和 `switches_at(t)`。提供整组 `position_ac_world_x_m`、`position_ac_world_z_m`、`speed_kmh` 时，位置参考由 `has_ref` 标识。 |
| 时序与开关 | Python 驾驶器在第 `k` 步开始时读取状态。回放中，记录在 `(k+1) * dt` 的指令把第 `k` 步状态推进到第 `k+1` 步。连续 CSV 输入按时刻插值，`extra_a`、`extra_c`、`extra_d` 三列分别以 0 或 1 记录开关，在记录时刻切换并保持。Laptime 直接使用 `rows`、`ts` 和 `switches_at(t)` 对有符号踏板插值，错移一帧就可能改变发车握手。 |
| 车辆脚本 | 加载 `data/script.lua` 的会话逐物理步把 Extra 开关交给 ECU，应用脚本输出的逐轮扭矩，并保留共享事件的名称及数值或字典载荷。使用模式选择的模组通过 `script_events["VehicleTelemetry"]["motor_ctrl_mode"]` 或 `script_events["motor_ctrl_mode"]` 回报实际模式。`sim.args.motor_mode` 是下游保存的期望值。脚本失效时，下游通过 `sim.car_script` 和 `sim.script_error` 识别失败。 |

方向盘角度和踏板百分比的转换均发生在输入边界。修改解析器时，可用开关边沿前一刻、边沿时刻及后一刻检查重放行为。[输入实现](src/driving_lab/inputs/controls.py) · [车辆脚本宿主](src/driving_lab/plugins/car_script.py) · [开关与共享事件测试](test/test_car_script.py)

## 3. 观测、车辆与轮胎

以下名称是 Python 观测字典中的键。所有逐轮序列均含四项，顺序固定为 **FL、FR、RL、RR**。速度、角度和滑移保持各自的单位。

| 用途 | 必需的数据与含义 |
| --- | --- |
| 路线与姿态 | `x`、`z` 是质心在世界 XZ 平面的位置（米）。`heading` 是从 +Z 朝 +X 为正的航向角（弧度），`yaw_rate` 为弧度/秒。`progress` 是环形 AI 线上的归一化进度，跨圈时回绕。`position_ac_world_x_m`、`position_ac_world_y_m`、`position_ac_world_z_m` 是含图形偏移的 AC 车模原点，供障碍物定位和遥测对齐。 |
| 速度与操纵 | `speed_kmh` 为 km/h，`vx_mps`、`vy_mps` 分别是车身前向、左向速度（m/s）。`steer_lock_deg` 是方向盘单侧极限，`steering_ratio` 是转向传动比，`wheelbase_m` 为轴距。`brake_pct` 是已施加的制动百分比。 |
| 轮胎运动 | `wheel_steer_rad`、`wheel_camber_rad`、`wheel_slip_angle_rad` 为弧度。`wheel_slip_ratio` 保留纵向滑移的正负号，`wheel_normalized_slip` 表示归一化组合滑移。 |
| 抓地和边界 | `wheel_load_n`（N）、`wheel_pressure_psi`（psi）、`wheel_rolling_radius_m`（米）、`wheel_temperature_c` 与 `wheel_practical_temperature_c`（°C）、`wheel_wear_grip`、逐轮 `surface_grip` 和全车 `track_grip`。`wheel_surface_keys` 给出四个接地点的路面材质键。提供 `wheel_contact_points_m` 时，其形状为 4 × 3，列为世界 X、Y、Z。平面车的回退路径根据姿态、轴距和轮距推算接地点。 |
| 条件遥测 | 车辆脚本提供的 `electric_wheel_torques_nm` 是四轮扭矩（N·m）。模组可在遥测载荷中另报 `FL_motor_torque_command_Nm` 等四轮指令。`collision_speed_mps` 记录碰撞速度，普通无碰撞步骤为 0。 |

`laptime_grip`、`loaded_peak_combined_slip` 和 `track_margin_m` 由下游写入观测。四轮全部出界才作废也是 Laptime 的判定，Driving Lab 负责暴露每个轮子的路面和几何数据。[观测组装](src/driving_lab/main.py) · [车辆快照](src/driving_lab/physics/vehicle.py)

规划器还直接调用以下物理接口。

- `driving_lab.ui.garage_setup.vehicle_configuration(car_dir, None)` 返回可传给 `driving_lab.physics.vehicle.Parameters.from_config(config)` 的车辆配置。`sim.vehicle.parameters` 暴露 `wheelbase_m`、`front_track_m`、`rear_track_m`、`cg_offset_left_m`、`mass_kg`、`brake_force_n`、`front_weight_fraction`、`brake_front_fraction` 和 `drive_front_fraction`。三个 `fraction` 均是前轴占比。[配置读取](src/driving_lab/ui/garage_setup.py) · [车辆参数](src/driving_lab/physics/vehicle.py)
- `sim.vehicle.tyres[0]` 与 `[1]` 分别是前轴和后轴模型。下游调用 `peak_tangent(load, pressure)`、`capacities(load, temperature, track_grip, speed=…, pressure=…)`、`envelope_parameters(load)` 和 `envelope_radius(tx, ty, exponent, shape)`。返回值分别为峰值侧偏角的正切、纵横向力容量二元组（N）、包络参数二元组和无量纲半径。保留 `cx_mult`、`camber_gain`、`brake_dx_mod`、`combined_brake_mult`，它们参与逐轮抓地估算。[轮胎实现](src/driving_lab/physics/tyre_model.py)
- `driving_lab.tracks.track_rules.vehicle_shape(directory, params, relative_to_cg=True)` 返回 `(geometry, ground_offset, hull)`。下游解包三项，并使用车身局部坐标中以质心为原点的 `geometry["center"]` 和 `geometry["size"]` 的 `x`、`z` 分量（米）计算障碍物间隙。[碰撞外廓](src/driving_lab/tracks/track_rules.py)

## 4. 赛道几何、计时和罚时

`driving_lab.tracks.track.Track(track_dir, spawn="grid", library_root=…)` 可独立于会话构造。对含有效 AI 线的赛道模组，以下数组共用同一组 **N 个点和 N 条闭合线段**。带下划线的成员已有下游直接读取，重命名时应保留兼容属性，直至调用方完成迁移。

| 成员 | 约定 |
| --- | --- |
| `root`、`center`、`_line` | 模组路径、顺赛道方向的中心线点序列、形状为 `(N, 2)` 的 XZ 坐标数组。末点的下一点是首点。 |
| `_unit`、`_length`、`_cum`、`length` | 每段的 XZ 单位切向量 `(N, 2)`、正的平面段长 `(N,)`、从 0 开始的累计距离 `(N+1,)`、总长度。距离单位为米，`_cum[-1]` 对应 `length`。 |
| `segment`、`lane_widths`、`surface.keys` | 当前投影段的索引、各点到**左边界和右边界**的距离 `(N, 2)`（米）、物理路面支持的材质键。沿切向 `(ux, uz)` 的左法向是 `(uz, -ux)`。下游将材质与 `driving_lab.content.csp_config.sections(path)` 读取的 `data/surfaces.ini` 对照。该函数按文件顺序返回节名和字段字典，节名和键为大写，值保留字符串。 |
| `gates`、`crossing(previous, current, gate=0)` | 计时门按通过顺序排列，第 0 门是起终点。每门为 `(XZ 中心, 指向前进方向的单位法向, 半宽米数)`。两点间正向穿过有效门宽时返回步内比例（0–1），其余情况返回 `None`。 |

计时器按门序推进，首次正向过起点开始计时，之后按步内交点插值结圈。`sim.timing.started` 是仿真秒数，未开始时为 `None`。`state["lap"]` 是已完成圈数。`sim.timing.last` 与步后观测的 `last_lap` 提供最近结果，其中 `number` 是圈号，`valid` 是有效标志，`raw_ms`、`penalty_ms`、`adjusted_ms` 均为整数毫秒，且 `adjusted_ms = raw_ms + penalty_ms`。有罚时的圈仍可有效。[赛道与过门几何](src/driving_lab/tracks/track.py) · [计时实现](src/driving_lab/tracks/lap_timing.py)

圈中要能读取 `sim.timing.rules.penalty_s`、步后观测的 `penalty_s`、`rules.incidents` 和 `rules.issues`。罚时累计与事件中的 `seconds` 使用**秒**。候选可能在终点前出界，已经发生的事件也要可读。结圈的 `incidents` 保留有序的 `{"reason": ..., "seconds": ...}` 记录和终点回调产生的罚时。下游用原因中的障碍物标识归因，例如模组写入的 `#<编号> contact`，主机应原样传递。声明式 `data/penalties.ini` 和赛道启用的 Lua 规则均有消费者。特定赛道还通过 `isinstance(rules, driving_lab.tracks.track_rules.TrackRules)` 和 `rules._run` 的真值检查 Lua 宿主是否就绪。若引入公开的就绪属性，应先迁移这处检查。[Lua 规则宿主](src/driving_lab/tracks/track_rules.py) · [计时边界测试](test/test_lap_timing.py) · [Lua 罚时测试](test/test_track_rules.py)

## 5. 条件快照、模组库和发行包

- `driving_lab.session_conditions` 暴露 `EnvironmentSettings`、`Conditions` 和 `wind_components(speed, direction)`。下游以 `mode="custom"`、`ambient_c`、`wind_speed_kmh`、`wind_direction_deg` 构造环境，调用 `Conditions.for_session(library, car_dir, track_dir, race={}, environment=weather)`，并对结果使用 `dataclasses.replace` 和 `asdict`。JSON 快照保留 `ambient_c`、`road_c`、`initial_tyre_c`、`grip`、`tyre_wear_rate`、`air_density_kg_m3`、`wind_x_kmh` 和 `wind_z_kmh`。温度单位为 °C。保存的物理风分量在重载时直接生效，0° 指向 −Z，90° 指向 +X。[环境实现](src/driving_lab/session_conditions.py) · [快照与复位测试](test/test_session_conditions.py)
- `driving_lab.platform_paths.library_root()` 返回 `Path`。Linux 使用绝对 `XDG_DATA_HOME` 下的 `driving-lab` 或默认的 `~/.local/share/driving-lab`，Windows 使用 `%LOCALAPPDATA%\Driving Lab`。下游按 `cars/<id>`、`tracks/<id>` 查找资产，也可显式指定模组库。保留模组目录与单次会话写入目录的独立性。[平台路径](src/driving_lab/platform_paths.py)
- Nix 入口通过 `bin/driving-lab` 定位同一安装中的 `lib/driving-lab/driving_lab`。下游启动脚本使用 `shell.nix` 提供的 `DRIVING_LAB_PYTHON`、`DRIVING_LAB_SDL2`、`DRIVING_LAB_GL`、`LD_LIBRARY_PATH` 和 `PATH`。Windows 入口从安装目录运行 `runtime/python.exe`，导入 `app/driving_lab`，从 `runtime/` 加载 `SDL2.dll` 等依赖。两端都需要允许独立的 Python 工作进程重新导入包。Laptime 还会从 `driving_lab.__file__` 所在目录读取发行版的 `.py`、`.lua` 文件，连同模组内容计算复核指纹。[Nix 安装布局](default.nix) · [Nix 运行环境](shell.nix) · [Windows 安装布局](packaging/windows/build.py)

## 提交 PR 前怎样验证

在 Driving Lab 仓库根目录运行现有测试。测试使用内置车辆、合成赛道和临时目录，可以在没有私人模组的环境中执行。

```sh
nix-shell --run '"$DRIVING_LAB_PYTHON" -m unittest discover -s test'
```

评审改名或移除接口的 PR 时，请指出受影响的调用、替代接口和迁移顺序。移动模块可保留旧路径的导入，替换几何缓存可保留只读兼容属性。改动物理或计时时，PR 应说明哪些数值预期改变，并用同一构建、条件快照和输入复跑，比较有效性、三个毫秒成绩及有序事件。跨构建检查时，参与指纹计算的源码、Lua 或模组文件发生变化，就应在对应构建上重新建立基线。

涉及轮序、坐标或输入时序的改动，可针对不对称轮载、带偏移的车身或恰好落在采样点的开关边沿补充回归用例。有配套的 Laptime 和兼容测试模组时，先确认下游导入的是待审构建，再在测试运行副本上用 Laptime 的 `--resume` 配合 `--jobs 2` 检查多进程续跑，用 `--verify` 检查匹配指纹的 CSV，用 `--replay` 检查图形回放。公开用例使用合成数据，个人模组、驾驶截图和实测遥测留在本地。[轴荷与轮胎测试](test/test_tyre_model.py) · [坐标和碰撞测试](test/test_collision_session.py) · [输入示例](examples/line_follower.py)
