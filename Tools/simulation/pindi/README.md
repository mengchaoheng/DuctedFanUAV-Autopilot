# PINDI DF4 SITL 复现

本分支用 DF4 Gazebo Classic SITL 复现论文的外扰悬停与舵扰动航向跟踪试验。历史 Experiment 2 的 PX4 提交是 `7f5cdc650d`，Gazebo Classic 提交是 `3230eee0c2`。论文配置对齐恒定舵效、执行器动态和 INDI 反馈，使用当前分支的外环与控制分配实现。

## 论文定量复现

### 构建和运行

需要 Gazebo Classic、PX4 的 SITL 构建环境和 Python 的 `pymavlink`、`pyulog`、`numpy`、`matplotlib`。先生成 DF4 模型并编译当前分支。Mac 同时安装 Classic 和 gz 时，构建设置参见下文。

```sh
DONT_RUN=1 make px4_sitl gazebo-classic_ductedfan4

python3 Tools/simulation/pindi/paper_run.py build/pindi-sitl/paper-100-original-imu \
  --count 100 --jobs 4 --speed 6

python3 Tools/simulation/pindi/paper_run.py build/pindi-sitl/paper-exp1-original-imu \
  --protocol exp1 exp1-5hz exp1-corrected tau=0.008 tau=0.01 tau=0.03 tau=0.05 tau=0.07 tau=0.08 tau=0.09 \
  kc=1 kc=2 kc=3 kc=4 kc=5 kc=6 --jobs 4 --speed 6
```

每次命令使用新的输出目录。脚本分别为每个条件建立 Gazebo master、PX4 实例、局部连接端口和空的 SITL 工作目录。Intel Homebrew 的 Classic 如不在 PATH 首位，可设置 `PINDI_GAZEBO_BIN=/usr/local/bin/gzserver`。可用 `--count 2 --methods INV PCA --jobs 2` 先验收起飞和时序。

**模型与控制链。** 论文配置启用恒定舵效 $F_i = 3\delta_i$，力臂使用 0.167 m 和 0.069 m，并恢复历史机身质量、推力模型参数和陀螺仪噪声设置。PX4 用 `USER_PINDI_TAU=0.03` 实现四舵一阶动态，Classic 直接接收其运动学舵角。分配器用未叠加扰动的舵状态计算 $Bu_0$，再用 `CA_TORQ_CUTOFF` 滤波。定常线性 $B$ 下，这与先对四舵独立低通再乘 $B$ 等价。延迟补偿设为零。现行 INV、DP_LPCA、PCA 和 WLS 后端以及当前 PX4 外环用于全部试验。

**Experiment 1。** 四阶段试验使用历史力矩预设与原日志中的换参数时刻，依次切换速率 P、INDI 的舵反馈低通旁路、启用舵反馈低通、舵反馈置零。`exp1` 使用当前滤波器实际的 1 Hz。`exp1-5hz` 显式设为 5 Hz，对应当年下限钳制后的实际值。`exp1-corrected` 按补充 ULog `07_12_00.ulg` 的时序复跑 20、8、5、1、0.5、0.3 Hz，脚本检查每段反馈实际生效的截止频率。扫描的每个条件在起飞后改时间常数或分配器估计舵效，保持被控对象的舵效为 3。以 Gazebo 记录的模型加载时刻为原点，在 150–250 s 外扰区间统计三轴角速度误差二范数及四分位数。

**Experiment 2。** 每种算法各用一次独立飞行，按原始日志的约 14 s 周期连续触发 100 次。设定值序列为当前航向、+45°、−45°、当前航向，每段 2 s。悬停高度 2.5 m、舵偏置 8°、分配限位 ±12°、反馈截止频率 10 Hz。关闭外部力矩。脚本保留完整的 400 次窗口，各条件使用相同的仿真种子和运行协议。

### 计算与绘图

将原 PINDI 数据目录传给分析脚本。需要 `12_02_42.ulg`、四组原始重复飞行 ULog、Experiment 1 的 ULog 与两个扫描数据目录中用于识别原运行的 MAT 文件名。跑补充试验时也需要 `07_12_00.ulg`，该日志的固件为 `0cd9ec1a51`，PINDI 仓库的补充结果与说明见 `61e3069927`。

```sh
python3 Tools/simulation/pindi/paper_figures.py build/pindi-sitl/paper-100-original-imu \
  --original /path/to/PINDI/data \
  --exp1-run build/pindi-sitl/paper-exp1-original-imu \
  --output build/pindi-sitl/paper-figures-original-imu
```

三轴误差用机体系实测角速度减设定值。新旧 ULog 都按每次触发后第 1–9 s 的 8 s 窗口做线性插值，在 250 Hz 网格上逐轴算 RMS。欧拉角误差按同一网格计算，并包络到 ±180°。原 MATLAB 脚本用于 Fig. 17 的命令起止标记实测相隔 10 s。复现图使用同一 8 s 口径重算原始日志和现有日志。也可用 `--published` 导入从原 `results/rms_data.mat` 导出的无表头 CSV，列顺序为算法 ID、三轴角速度 RMS、三轴角度 RMS。

Fig. 14–16 左列重绘论文代表架次，右列展示当前每组滚转与俯仰 RMS 合成量最接近中位数的一次。Fig. 15 的分配误差换算至角加速度单位，舵量用分配后、执行器动态和舵偏置之前的命令。Fig. 17 使用全部试验，逐次结果保存在 `rms_per_trial.csv`。Experiment 1 另外输出阶段对比图、时间常数和舵效失配扫描图。

### Experiment 2 历史 IMU 噪声

四组各完成 100 次。下表为论文 8 秒口径的逐次 RMS 中位数，单位为 °/s。

| 算法 | 原日志 Roll / Pitch / Yaw | 当前 Roll / Pitch / Yaw |
|---|---:|---:|
| INV | 12.63 / 12.46 / 40.30 | 11.89 / 12.57 / 42.90 |
| WLS | 22.57 / 21.59 / 43.74 | 5.48 / 5.35 / 43.57 |
| DIR（DP_LPCA） | 20.92 / 22.95 / 44.13 | 21.01 / 22.59 / 44.38 |
| PCA（PINDI） | 4.10 / 4.13 / 46.95 | 4.03 / 4.03 / 48.08 |

PCA 在两代日志中的 Roll/Pitch 角速度和姿态 RMS 都最低。当前 PCA 的 Roll/Pitch 角速度 RMS 较次优的 WLS 分别低 26% 和 25%，航向 RMS 与其余组同量级，数值最高。当前 WLS 的 Roll/Pitch 误差较原日志大幅降低。四组 rate INDI 在所有计分窗口持续生效，WLS 的 solver fallback 约占其计分窗口样本的 0.06%，其余三组为 0%。记录里的 PX4 构建提交为 `da8bd66ebf`。

### Experiment 2 当前默认 IMU 噪声对照

每组 100 次，共 400 次，窗口内 rate INDI 生效比例均为 100%，舵面矩阵 fallback 为 0%。下表给出按同一 8 秒网格重算的三轴角速度 RMS 中位数，单位为 °/s。

| 算法 | 原日志 Roll / Pitch / Yaw | 当前 Roll / Pitch / Yaw |
|---|---:|---:|
| INV | 12.63 / 12.46 / 40.30 | 10.10 / 10.13 / 40.62 |
| WLS | 22.57 / 21.59 / 43.74 | 3.68 / 3.59 / 41.50 |
| DIR（DP_LPCA） | 20.92 / 22.95 / 44.13 | 15.00 / 14.97 / 41.73 |
| PCA | 4.10 / 4.13 / 46.95 | 0.85 / 0.86 / 44.76 |

PCA 在新旧两组的 Roll/Pitch 角速度和姿态 RMS 都最低。新版 WLS 的 Roll/Pitch 结果改善，三个非 PCA 对照组的排序随实现变化。当前航向角速度 RMS 中位数分布在 40.62–44.76 °/s，PCA 的收益集中在 Roll/Pitch。使用 `--native-imu` 可重复这一对照。日志位于 `build/pindi-sitl/paper-100`，绘图与比较 CSV 位于 `build/pindi-sitl/paper-figures`。本次飞控二进制对应 `da8bd66ebf`。

### Experiment 1 与原始试验及修正后的补充试验对照

1. **抗扰与反馈。** 开启 INDI 后，当前 Roll/Pitch 角速度 RMS 由 26.46 / 32.56 降至 4.60 / 5.91 °/s。舵反馈置零后回到 29.67 / 35.74 °/s。原日志同阶段为 29.93 / 32.23、5.35 / 5.67、28.54 / 36.51 °/s。舵反馈旁路且 $H_1=8$ Hz 时，原日志出现的航向振荡在当前阶段中没有重现。
2. **截止频率。** 旧原日志最后一段的实际截止频率是 5 Hz。按 5 Hz 同跑，原/当前 Roll/Pitch RMS 为 4.89 / 8.21 与 4.86 / 7.89 °/s。补充 ULog 后来的真实低截止频率试验与当前结果吻合。从 8 降到 1 Hz 时，原补充日志由 4.79 / 7.00 升至 10.43 / 22.17 °/s，当前由 4.43 / 6.88 升至 10.29 / 22.48 °/s。当前降到 0.3 Hz 仍保持高度，Roll/Pitch RMS 升至 28.73 / 46.53 °/s。`Experiment_1_corrected_cutoffs.png` 与 `experiment1_corrected_cutoffs.csv` 使用每次改截止频率后 2 s 起、下次切换前 0.5 s 止的 250 Hz 网格。
3. **执行器时间常数（Fig. 12）。** 在原日志和当前共有的 0.008–0.08 s 范围，三轴角速度误差范数的中位数随时间常数增加，当前为 6.85–11.23 °/s，原日志为 7.02–11.33 °/s。原论文正文报告 0.09 s 时失稳，归档 Fig. 12 脚本实际绘制到 0.08 s。当前 0.09 s 完成 100 s 外扰悬停，误差范数中位数升至 13.90 °/s。
4. **舵效失配（Fig. 13）。** 原日志最低误差对应估计舵效 2，当前对应估计舵效 3，二者的误差范数中位数分别为 7.24 与 7.80 °/s。当前估计值为 1 或 2 时出现持续航向跟踪误差，Yaw 角速度 RMS 分别达到 200.59 和 147.09 °/s。估计值 3–6 的新旧误差范数分布接近。图中纵轴用对数刻度。

## Experiment 2 快速单架次验证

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

以上两条命令分别用于 Classic 和 gz，均使用各自默认的动压舵效。定量复现用本页开头的 Classic 启动器生成恒定舵效和一阶舵动态配置。

本机验证中，完整 DF4 Classic SITL 加载了 30 s 开始、持续 150 s 的预设。独立 gz 插件测试记录了仿真第 30 秒开始施加扰动力矩。

[PINDI 原始试验步骤](https://github.com/mengchaoheng/PINDI/blob/main/settings.md)
