# PINDI DF4 SITL 复现

本分支在 `df-main` 的 DF4 模型和 rate INDI 上复跑论文的试验流程。历史 Experiment 2 的 PX4 提交是 `7f5cdc650d`，Gazebo Classic 提交是 `3230eee0c2`。两版的舵面气动、执行器动态、分配器与 INDI 反馈实现有差异，结果用于比较当前实现下的四组算法。

## Experiment 2

在新启动的 DF4 Gazebo Classic 实例上运行。需要 Python 环境提供 `pymavlink`、`pyulog` 和 `numpy`。仿真时设定 `SDLOG_PROFILE=17`，记录姿态、航向参考、分配器状态和 rate INDI 状态。

对照验证使用独立的空 SITL 工作目录，避免上一次飞行保存的参数覆盖 DF4 默认值。

```sh
PX4_PINDI_EXTERNAL_DIST=0 PX4_PARAM_SDLOG_PROFILE=17 HEADLESS=1 make px4_sitl gazebo-classic_ductedfan4
```

本机同时安装了 Classic 和 gz，验证 Classic 时在现有构建目录中用 `cmake -S . -B build/px4_sitl_default -DCMAKE_DISABLE_FIND_PACKAGE_gz-transport=ON` 避开两套 Protobuf 的混用。要用下面的 gz 启动命令，需要使用启用了 gz transport 的构建。

在另一个终端，从同一仓库根目录启动试验。脚本使用本地 MAVLink UDP 14540，按 INV、WLS、DIR、PCA 顺序完成一架次并正常降落。

```sh
python3 Tools/simulation/pindi/experiment2.py
```

脚本用 Offboard 固定水平位置，悬停高度为本地起飞点以上 2.5 m。关闭 OM-MPC 和加速度 INDI，打开 rate INDI，设置 `IMU_DGYRO_CUTOFF=10`、`CA_TORQ_CUTOFF=10`、`MC_YAW_WEIGHT=1`。悬停稳定后打开舵扰动，再逐组切换分配器并触发方波。单独调试一组可加 `--methods INV`，分析对应日志时使用相同选项。

### 手动操作

1. 保持 DF4 定点悬停，先设 `MC_INDI_RATE_EN=1`、`MPC_INDI_ACC_EN=0` 和 `MPC_EN=0`，滤波和航向权重与自动脚本一致。
2. 在 PX4 Shell 执行 `param set USER_DIST_MAG 0.13962634` 和 `param set USER_ADD_DIST 1`。8° 偏置按历史试验的归一化舵指令顺序施加；分配器指令范围从 ±20° 收到 ±12°。
3. 对四组分别执行 `param set CA_METHOD 3`（INV）、`7`（WLS）、`4`（DIR 对照组 DP_LPCA）、`6`（PCA）。每次切换后先等姿态稳定。
4. 每组执行 `param set USER_ADD_REF 1`。触发时捕获当前航向，依次保持基准、基准 +45°、基准 −45°、基准各 2 s。看到 `PINDI yaw square done` 后，执行 `param set USER_ADD_REF 0`，再开始下一组。只在 DF4 Classic 的空中位置控制下触发。
5. 最后一组完成后执行 `param set USER_ADD_DIST 0` 并降落。

### 比较结果

对该架次的 ULog 运行分析脚本。默认飞行日志位于 `build/px4_sitl_default/rootfs/log`。

```sh
python3 Tools/simulation/pindi/experiment2.py --ulog path/to/flight.ulg > comparison.csv
```

比较窗口覆盖两个 ±45° 平台和各自的跟踪瞬态，共 4 s。分析脚本检查了两段实际航向设定值和舵面分配矩阵生效的算法。CSV 给出包络到 ±180° 的航向 RMS 误差、最大水平位置偏差、归一化力矩分配残差 RMS、至少一片舵达到分配约束的样本比例、求解 fallback 比例与 rate INDI 生效比例。论文箱线图每组有 100 次仿真，单架次结果仅对应一次四组比较。

### 本次验证

PX4 `74d52cc2ed`，Gazebo Classic `9c964628`。四组均完成，着陆后正常上锁。四组窗口内 rate INDI 均为 100%，分配 fallback 均为 0%。

| 分配算法 | 航向 RMS（°） | 最大水平偏差（m） | 分配残差 RMS（归一化） | 达到舵量约束 |
|---|---:|---:|---:|---:|
| INV | 26.52 | 0.123 | 0.1322 | 21.0% |
| WLS | 27.28 | 0.082 | 0.0981 | 15.0% |
| DIR（DP_LPCA） | 26.35 | 0.094 | 0.1486 | 26.0% |
| PCA | 28.20 | 0.056 | 0.1046 | 14.5% |

本机原始 ULog、CSV 和对比图保存在 `build/pindi-sitl/run.2SUevd`。

## Experiment 1 的外部力矩配置

Classic 和 gz 的 DF4 模型都配置了历史外扰。模型生成 30 s 后，在机体系 FLU 施加 150 s，Roll 和 Pitch 的幅值均为 0.1 N·m，频率分别为 0.2 Hz 和 0.4 Hz。默认关闭。启动单独的实例并在扰动前进入悬停，保持 `USER_ADD_DIST=0` 和 `USER_ADD_REF=0`。

```sh
PX4_PINDI_EXTERNAL_DIST=1 HEADLESS=1 make px4_sitl gazebo-classic_ductedfan4
PX4_PINDI_EXTERNAL_DIST=1 HEADLESS=1 make px4_sitl gz_ductedfan4
```

以上两条命令分别用于 Classic 和 gz。现有模型的舵效随动压变化，论文模型使用恒定舵效。外扰预设重现输入扰动，严格对照论文曲线时还需对齐舵效与执行器模型。

本机验证中，完整 DF4 Classic SITL 加载了 30 s 开始、持续 150 s 的预设。独立 gz 插件测试记录了仿真第 30 秒开始施加扰动力矩。

[PINDI 原始试验步骤](https://github.com/mengchaoheng/PINDI/blob/main/settings.md)
