# V31 草图闭环仿真

早期草图用于回归测试。模型从左下开口出发，经 J1 按蓝条左转、J2 按红条右转，沿普通弯道到中央绿条停车。黄色忽略。五个路口保留 reference.jpg 的连接关系，geometry.png 和 geometry.svg 标明归一化地图。轨迹来自仿真器的车轴位置。当前实车演示路线另行验证。

## 运行

在已安装 Verilator、NumPy 的 WSL 环境执行以下命令。正式比较时使用同一个固定库，并为每个候选版本保留独立结果目录。

```sh
python3 sim/sketch/make_worlds.py
python3 sim/sketch/run.py all --library validation_v31/cache/BUILD_HASH/robot.so --output validation_v31/sketch_runs/RUN_NAME
python3 sim/sketch/finalize.py validation_v31/sketch_runs/RUN_NAME --library validation_v31/cache/BUILD_HASH/robot.so
python3 sim/sketch/extra_angles.py --generate-only
python3 sim/sketch/extra_angles.py --angle 105 --library validation_v31/cache/BUILD_HASH/robot.so --output validation_v31/extra_runs/RUN_NAME
python3 sim/sketch/extra_angles.py --angle 120 --library validation_v31/cache/BUILD_HASH/robot.so --output validation_v31/extra_runs/RUN_NAME
python3 sim/sketch/extra_report.py validation_v31/extra_runs/RUN_NAME --library validation_v31/cache/BUILD_HASH/robot.so
```

可用一个或多个场景名代替 `all`。省略 `--library` 时，runner 调用 build.py 编译实际 RTL。

可通过 `python3 sim/sketch/replay_capture.py CAPTURE/frame.hex --library PATH/robot.so --expect-both` 重放实际的 RGB565 抓图，检查最后三帧是否都识别到左右出口。添加 `--mirror` 可验证镜像。静态重放用同一帧验证感知，车辆移动与转弯由闭环场景验证。

用 `--warmup STRAIGHT/frame.hex --expect-approach 1` 可先重放实际直线抓图，再检查蓝条分岔是否进入左转接近状态。直线阶段不能报出卡片或分岔。

对红条抓图使用 `--expect-card 4` 检查右转指令和误停。用 `--warmup STRAIGHT/frame.hex --expect-approach 4` 检查车辆从跟线进入右转接近状态。

对绿条抓图使用 `--expect-stop`。该检查要求首个绿停结果立刻锁存并禁止驱动，从下一相机采样开始持续发送零 PWM。可加直线热身检查车辆从跟线进入停车。

## 场景和判据

- `full_correct` 验证整条路线，必须实际经过选定支路，依次左转和右转，最后停车。
- `j1_red_wrong_route` 验证红条指定了可通行的右支路，即使右支路偏离目标路线，车辆仍执行指令。
- `j1_yellow_ignored`、`j3_yellow_ignored`、`j1_missing`、`j1_mixed` 验证等待。黄色须在实际 RGB 中可见且不得产生指令。混色例要求蓝、红同时可见，且 RTL 报告冲突。
- `j1_yellow_then_blue` 与 `j1_missing_then_blue` 验证先停车，随后识别放入当前视野的蓝条。
- `green_priority` 和 `green_with_red_priority` 检查停车锁定。在红色方向条同时可见时，绿条仍要求停车，禁止开始转弯。识别绿停后的下一采样帧起，实际发送的 PWM 必须持续为零。
- 90° 左右转覆盖 75/100/125/150 mm 色条中心距。60° 和 75° 左右转覆盖 100/190 mm，105° 和 120° 是单独的扩展测试。条长均为 100 mm。实际摆法见 CARD_PLACEMENT.md。
- `ordinary53_left`、`ordinary90_right` 验证无色条的普通弯道。单出口不能误报为需要等待颜色的分岔。

每例保存 `summary.json`、逐帧 `rtl.json`、`path.csv`、相机画面及轨迹 SVG。判定包括实际驶入出口、车轴距胶带、停车轮速、故障和异常整车倒退。色条路口转弯和独立普通弯道结束后，在 320 ms 窗内记录近行白线中心范围、相对出口的车轴横向偏差和偏航。近行持续可见且偏离画面中心 159.5 像素最多 64 像素，车轴横向偏差最多 24 mm，转弯结束后 200 ms 的车头与出口方向差最多 10°。

目标场景的绿停范围取自仿真相机。在停车识别区域内，最远地面射线落点距车轴 249.4 mm。100 × 30 mm 绿条半对角为 52.2 mm，条中心的模型可见界限向上取整为 302 mm。首次识别和停车后的车轴均须在该范围内。报告单独记录绿条首次锁存时间、实际 PWM 归零时间及锁存后滑行量。可运行 `python3 sim/sketch/green_visibility_bound.py` 复算模型界限。

## 模型

实际渲染的 RGB 像素经 RTL 识别和控制，再由实际 UART PWM 驱动老师的底盘模型。时钟为 2 MHz，每相机帧 79,968 tick，即 39.984 ms。UART 底盘指令发送间隔为 20 ms。

场地采用明确的仿真假设。胶带宽 24 mm，相机高 75 mm、下俯 45°、前伸 100 mm。底盘沿用老师模型，PWM 死区为 15，每个超出死区的 PWM 步进对应 5.285 mm/s，速度一阶响应时间 0.15 s，有效转向轮距参数为 0.617 m。

老师原地面绘制将白胶带置于纸条上方。`ground_patches.py` 调整渲染层次，使条覆盖胶带。输入是地面投影得到的 RGB 像素。
