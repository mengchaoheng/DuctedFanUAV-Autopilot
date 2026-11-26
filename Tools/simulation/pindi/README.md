# PINDI DF4 SITL 复现

本分支用 DF4 Gazebo Classic 或 SIH SITL 复现论文的外扰悬停与舵扰动航向跟踪试验。历史 Experiment 2 的 PX4 提交是 `7f5cdc650d`，Gazebo Classic 提交是 `3230eee0c2`。论文配置对齐恒定舵效、执行器动态和 INDI 反馈，使用当前分支的外环与控制分配实现。

## 论文定量复现

### 构建和运行

需要 Gazebo Classic、PX4 的 SITL 构建环境和 Python 的 `pymavlink`、`pyulog`、`numpy`、`matplotlib`。发布图使用 MATLAB 和 Statistics and Machine Learning Toolbox。先生成 DF4 模型并编译当前分支。Mac 同时安装 Classic 和 gz 时，构建设置参见下文。

```sh
DONT_RUN=1 make px4_sitl gazebo-classic_ductedfan4

python3 Tools/simulation/pindi/paper_run.py build/pindi-sitl/paper-100-historical-posctl \
  --count 100 --jobs 4 --speed 6

python3 Tools/simulation/pindi/paper_run.py build/pindi-sitl/paper-fig16-historical-traces \
  --protocol exp2-traces --jobs 1 --speed 6

python3 Tools/simulation/pindi/paper_run.py build/pindi-sitl/paper-exp1-historical-imu \
  --protocol exp1 exp1-5hz exp1-corrected tau=0.008 tau=0.01 tau=0.03 tau=0.05 tau=0.07 tau=0.08 \
  tau=0.09 tau=0.10 tau=0.11 \
  kc=1 kc=2 kc=3 kc=4 kc=5 kc=6 --jobs 4 --speed 6
```

每次命令使用新的输出目录。脚本分别为每个条件建立 Gazebo master、PX4 实例、局部连接端口和空的 SITL 工作目录。Intel Homebrew 的 Classic 如不在 PATH 首位，可设置 `PINDI_GAZEBO_BIN=/usr/local/bin/gzserver`。可用 `--count 2 --methods INV PCA --jobs 2` 先验收起飞和时序。

**模型与控制链。** 论文配置启用恒定舵效 $F_i = 3\delta_i$，力臂使用 0.167 m 和 0.069 m，并恢复历史机身质量和推力模型参数。定量复现默认使用历史 IMU 噪声。陀螺白噪声密度为 0.004 rad/s/√Hz，约为当前插件默认值的 4.6 倍。加 `--native-imu` 可运行当前插件噪声对照。PX4 用 `USER_PINDI_TAU=0.03` 实现四舵一阶动态，Classic 直接接收其运动学舵角。试验脚本设 `USER_PINDI_H1=1`，在 DF4 Classic SITL 启用论文的二阶 Butterworth 角加速度滤波，`IMU_DGYRO_CUTOFF` 使用论文的原始截止频率。加 `--h1-scale 0.7` 可重跑匹配外扰频段相位的一阶对照。分配器用未叠加扰动的舵状态计算 $Bu_0$，再用 `CA_TORQ_CUTOFF` 滤波。定常线性 $B$ 下，这与先对四舵独立低通再乘 $B$ 等价。延迟补偿设为零。试验沿用当前 PX4 外环和四种分配器。

**Experiment 1。** 起飞稳定后进入原 ULog 使用的 Auto Hold。`exp1-corrected` 按补充 ULog `07_12_00.ulg` 的时序复跑，是 Fig. 9*–11* 的对照。二阶 $H_1$ 依次使用 30、20、10、8 Hz。修正后的 $H_2$ 依次使用 20、8、5、1、0.5、0.3 Hz，脚本检查每段实际生效的截止频率。`exp1` 和 `exp1-5hz` 复跑早期短流程，分别用真实的 1 Hz 和旧程序下限钳制后的 5 Hz。扫描的每个条件在起飞后改时间常数或分配器估计舵效，保持被控对象的舵效为 3。以 Gazebo 记录的模型加载时刻为原点，在 150–250 s 外扰区间统计三轴角速度误差二范数及四分位数。

**Experiment 2。** Fig. 17 每种算法各用一次独立飞行。按原 ULog 自动起飞、进入 Auto Hold，确认悬停后开启舵扰动，再切入 Position 模式。脚本发送中立摇杆输入，并在切换后再次确认悬停，然后触发 `USER_ADD_REF`。起飞沿用机体当时的航向。每隔约 14 s 触发一次，累计 100 次，设定值为当前航向、+45°、−45°、当前航向，每段 2 s。Position 模式下，方波在位置控制器算出姿态设定值后施加，沿用原日志的注入位置，两次之间保持基准航向。名义起飞高度 2.5 m、舵偏置 8°、分配限位 ±12°，$H_1$ 和 $H_2$ 均设为 10 Hz。关闭外部力矩。

Fig. 14–16 用 `exp2-traces` 单独重跑。按 `12_02_42.ulg` 中的时序，在同一架次依次切换 INV、WLS、DIR、PCA，每次各触发一段方波。

用 `--protocol exp2-offboard` 可重跑早期 Offboard 对照，日志位于该输出目录的 `exp2-offboard` 子目录。

### DF4 SIH 后端

在已有 SITL 构建中可执行 `cmake --build build/px4_sitl_default --target px4`，新构建可用 `make px4_sitl`。SIH 试验由 PX4 进程直接启动。

```sh
python3 Tools/simulation/pindi/paper_run.py build/pindi-sitl/sih-paper-final-100 \
  --simulator sih --count 100 --jobs 4 --speed 8

python3 Tools/simulation/pindi/paper_run.py build/pindi-sitl/sih-paper-final-exp1 \
  --simulator sih --protocol exp1-corrected exp1 exp1-5hz exp2-traces \
  tau=0.008 tau=0.01 tau=0.03 tau=0.05 tau=0.07 tau=0.08 tau=0.09 tau=0.10 tau=0.11 \
  kc=1 kc=2 kc=3 kc=4 kc=5 kc=6 --jobs 4 --speed 6
```

如果本机的 SIH 进程未能启动日志器或 MAVLink，启动器会保留 `.startup-failed` 日志并用空工作目录重试一次。

启动器显式选择 `SIH_DF_PINDI=1`，配置 250 Hz、1.372 kg、53.7824 N 最大推力和 0.167 / 0.069 m 力臂，启用 Classic 的恒定舵效 $F_i=3\delta_i$ 与历史 IMU 白噪声及偏置随机过程。SIH 的原生舵机惯性设为零，四舵动态由 PX4 分配器实现，标称 30 ms。SIH 物理端同时补齐从 Classic 命令和真实角速度日志测得的两步（8 ms）执行通道时延。两套时延分别对应舵机响应与仿真接口。论文配置关闭 SIH 的测距输出，对齐 Classic 的高度保持输入。常规 SIH 配置的 `SIH_DF_PINDI` 默认为 0。

两套后端复用四算法、WLS 等价权重、二阶 $H_1$、$H_2$ 滤波和 Position 模式方波。Experiment 1 使用 SIH 已有的外扰窗口，机体系 FRD 滚转和俯仰力矩幅值分别为 +0.1 和 −0.1 N·m，对应 Classic 的 FLU 输入，频率分别为 0.2 Hz 和 0.4 Hz。阶段试验在启动后 30 s 施加 150 s，扫描试验在 150 s 施加 100 s。Experiment 2 关闭外部力矩，舵偏置由分配器注入。使用 `--native-imu` 可在相同 SIH 被控对象上对比 SIH 默认 IMU。

可沿用下文的原版 MATLAB 流程，设置 `--exp1` 和 `--exp2` 为上面的 SIH 输出目录，设置 `--trace-run build/pindi-sitl/sih-paper-final-exp1/exp2-traces`，并给 `--output` 单设 SIH 图版目录。

修正低通试验中，SIH 的 $H_2$ 旁路阶段重现了约 5.67 Hz 的航向振荡。$H_1$ 降到 8 Hz 后 6 秒内，Classic 的航向角速度误差 RMS 是 30.86 °/s，最终 SIH 为 34.87 °/s。使用测距的早期 SIH 对照从补齐时延前的 4.30 °/s 升到补齐后的 32.17 °/s。$H_2$ 从 8 Hz 降至 1 Hz 时，最终 SIH 的滚转和俯仰误差从 4.59 / 6.98 升至 10.40 / 22.59 °/s，Classic 为 4.47 / 6.92 至 10.33 / 22.45 °/s。执行器时间常数的误差突增仍有差异，本次 Classic 在 0.10 s 已明显跃升，SIH 在 0.11 s 才达到相同量级。

舵效估计为 2 时两边均取得最低的误差范数中位数，Classic 与 SIH 分别为 7.30 和 7.27 °/s。按旧 MATLAB Fig. 17 口径，各算法均完成 100 次。下表为三轴角速度 RMS 中位数（Roll / Pitch / Yaw，°/s）。

| 分配器 | Classic | SIH |
|---|---:|---:|
| INV | 10.89 / 9.51 / 35.00 | 10.65 / 9.39 / 34.53 |
| WLS | 20.81 / 17.55 / 38.52 | 18.88 / 16.28 / 37.31 |
| DIR | 22.55 / 23.71 / 38.36 | 18.53 / 19.53 / 37.47 |
| PCA（PINDI） | 4.01 / 4.01 / 39.84 | 4.06 / 4.07 / 39.42 |

PINDI 的 100 次水平位置 RMS 中位数在 Classic 和 SIH 分别为 0.257 m 和 0.260 m。SIH 的 DIR 高度设定值保持在约 2.46 m，启用测距的诊断批曾漂移至约 3.8 m。单架次 Fig. 16 中，WLS 水平 RMS 的差距仍较大，Classic 为 0.211 m、SIH 为 0.517 m，两批各 100 次的 WLS 中位数为 0.296 m 和 0.307 m。

### 论文与当前参数的对应关系

| 试验量 | 原实现和参数 | 当前复现参数 |
|---|---|---|
| 舵一阶惯性 | `USER_ACTUATOR=1`、`USER_TIME_CONST=0.03 s`，扫描时改变时间常数 | `USER_PINDI_TAU=0.03 s`，扫描沿用同一组秒值 |
| 角加速度滤波 H₁ | `IMU_DGYRO_CUTOFF`，二阶 Butterworth | `USER_PINDI_H1=1`，沿用原 `IMU_DGYRO_CUTOFF` 值 |
| 舵位置反馈滤波 H₂ | `USER_CS_CUTOFF`，对四片舵的位置低通后再乘舵效矩阵 | `CA_TORQ_CUTOFF`，对乘舵效矩阵后的力矩低通。固定矩阵与各轴同滤波器时两者等价。频率取修正试验的实际值 |
| INDI 角速度比例增益 | `USER_INDI_R_P`、`USER_INDI_P_P`、`USER_INDI_Y_P` 均为 12 | `MC_INDI_R_P`、`MC_INDI_P_P`、`MC_INDI_Y_P` 均为 12。机体系惯量沿用 $(0.01149, 0.01153, 0.00487)\ \mathrm{kg\,m^2}$ |
| 舵效估计 | `USER_OMEGA_2_F`，标称 $\hat k_c=3$ | `CA_SV_CS*_TRQ_*` 为舵角归一化命令达到 1 时的力矩，滚转、俯仰非零项为 $\pm\hat k_c L_1 a$，航向项为 $+\hat k_c L_2 a$。$L_1=0.167$ m，$L_2=0.069$ m，$a=20\pi/180$。扫描只改变 $\hat k_c$，Gazebo 的真实 $k_c$ 始终为 3 |

#### WLS 的论文参数与等价换算

**论文参数。** `7f5cdc650d` 的 `wls_alloc_gen()` 使用 $W_v=I_3$、$W_u=I_4$、$u_d=0$、$\gamma=10^6$，舵角约束为 $[-12^\circ,12^\circ]$。正则项中的舵角以 rad 计，虚拟控制跟踪误差 $e_\alpha$ 以 rad/s² 计。论文里的 WLS 参数按这一坐标系报告，目标函数是 $\lVert u-u_d\rVert_2^2+\gamma\lVert e_\alpha\rVert_2^2$。

**当前 PX4 的坐标。** 设 $\bar u$ 为以 20° 为满量程的归一化舵量，$\bar e_\tau$ 为分配器中的归一化力矩误差，$J=\operatorname{diag}(0.01149,0.01153,0.00487)$ 为机体系惯量，$D_\tau$ 为从物理力矩到归一化力矩的尺度。两套变量的关系为

$$
u=a\bar u,\qquad e_\alpha=J^{-1}D_\tau^{-1}\bar e_\tau.
$$

对于本试验四舵布局，$D_\tau^{-1}=\operatorname{diag}(\sqrt{2}k_cL_1a,\sqrt{2}k_cL_1a,4k_cL_2a)$。代入 $k_c=3$ 后，日志中的 $D_\tau$ 对角线应为约 $(4.043336,4.043336,3.459890)$。把上式代回论文目标函数，就得到当前求解器应使用的权重和限位。

| 项目 | 论文参数 | 当前 PX4 等价参数 |
|---|---|---|
| Roll / Pitch / Yaw 跟踪权重 | $W_v=I_3$ | `CA_WLS_R_W=21.52485`、`CA_WLS_P_W=21.45017`、`CA_WLS_Y_W=59.34836` |
| 舵量正则权重 | $W_u=I_4$ | `CA_WLS_U_W=0.34906585` |
| 跟踪项倍率 | $\gamma=10^6$ | `CA_WLS_GAM=1000000` |
| 舵量目标与限位 | $u_d=0$，每舵 $\pm12^\circ$ | 零配平，归一化限位 $\pm0.6$ |

`--current-wls-weights` 保留当前归一化力矩等权的对照。换算到角加速度后，该对照的 Yaw 平方误差权重约为 Roll 的 13%。这也是两种设置在舵饱和时给各轴分配不同力矩的原因。

### 复跑论文原版 MATLAB 脚本

使用 PINDI 仓库中包含截止频率修正的版本 `61e3069927`。先准备当前 ULog 的兼容输入。从 PX4 仓库根目录运行，替换 `project` 为本机的 PINDI 仓库路径。

```sh
project=/path/to/PINDI
bundle=build/pindi-sitl/paper-pindi-posctl-compare
pindi_inputs() {
  python3 Tools/simulation/pindi/prepare_pindi_matlab.py --repo "$PWD" \
    --project "$project" --output "$bundle" \
    --exp1 build/pindi-sitl/paper-exp1-historical-imu \
    --exp2 build/pindi-sitl/paper-100-historical-posctl --part "$1"
}
pindi_inputs exp1
pindi_inputs rms
```

以下命令从 PX4 仓库根目录的 MATLAB 会话运行。适配器只生成旧格式的 `log.data` MAT 文件。六个 PINDI 绘图文件及依赖按原样复制到 `legacy_project`，图由原文件直接导出到 `results`。

```matlab
addpath(fullfile(pwd, 'Tools', 'simulation', 'pindi'));
bundle = fullfile(pwd, 'build', 'pindi-sitl', 'paper-pindi-posctl-compare');
materialize_legacy_inputs(bundle, 'exp1');
materialize_legacy_inputs(bundle, 'rms');
cd(fullfile(bundle, 'legacy_project'));
test5_2_1_1         % Fig. 9–11 的原论文短流程
test5_2_1_1_replay  % Fig. 9–11 的补充修正版
test5_2_1_2         % Fig. 12
test5_2_1_3         % Fig. 13
test5_2_2RMS        % Fig. 17
s = load(fullfile('results', 'rms_data.mat'));
writematrix([s.group_ids s.all_rms_rates s.all_rms_att], fullfile('..', 'legacy_rms.csv'));
```

在同一个 shell 会话准备单架次输入，然后回到已位于 `legacy_project` 的 MATLAB 会话。

```sh
python3 Tools/simulation/pindi/prepare_pindi_matlab.py --repo "$PWD" \
  --project "$project" --output "$bundle" \
  --exp1 build/pindi-sitl/paper-exp1-historical-imu \
  --exp2 build/pindi-sitl/paper-100-historical-posctl \
  --part tracking --trace-run build/pindi-sitl/paper-fig16-historical-traces/exp2-traces
```

```matlab
materialize_legacy_inputs(fileparts(pwd), 'tracking');
test5_2_2           % Fig. 14a、14b、15a、15b、16
```

Fig. 17 沿用旧 MATLAB 脚本中实际相隔 10 s 的命令标记。当前 ULog 按方波触发时刻和 10 s 后的时间写入兼容标记。Fig. 14–16 保留旧脚本的 8 s 绘图窗口，四段数据都来自同一架次，触发时刻在 `representative_trials.csv`。也可省略 `--trace-run`，从 100 次重复试验中按 Roll/Pitch 角速度 RMS 合成量和水平位置 RMS 两个百分位选取最接近中位数的样本。短流程 Fig. 9–11 使用旧滤波器实际生效的 5 Hz，图内保留原稿的名义 1 Hz 标注。修正版使用实测的 1、0.5、0.3 Hz。Fig. 12 保留原图六个时间常数，额外三个工况可从 ULog 单独核查。

### Position 模式复跑与 Fig. 16

四组首次触发前 1.5 s 的水平速度峰值均低于 0.16 m/s，垂直速度峰值低于 0.02 m/s。核对 400 段原始 ULog，方波窗口均在 Position 模式，实际姿态设定值均出现相对基准的 +45°、−45° 平台。起飞参数和原 ULog 相同，均为 2.5 m。单架次复现的本地垂向位置约为 −2.5 m，论文图源日志约为 −2.94 m。

| 算法 | 原图单架次 RMS（m） | 复跑单架次 RMS（m） | 原日志 100 次中位数（m） | 复跑 100 次中位数（m） |
|---|---:|---:|---:|---:|
| INV | 0.320 | 0.226 | 0.295 | 0.261 |
| WLS | 0.272 | 0.211 | 0.301 | 0.296 |
| DIR | 0.223 | 0.354 | 0.321 | 0.378 |
| PCA（PINDI） | 0.223 | 0.170 | 0.266 | 0.257 |

早期 Offboard 图按滚转和俯仰角速度选样。PINDI 第 40 次在绘图窗口开始时已经偏离位置设定点 0.484 m，该样本的水平 RMS 为 0.427 m，约在 100 次的第 94 百分位。该批的中位数为 0.271 m。原 ULog 触发前约为 91° 航向，早期 Offboard 固定为 0°。同一架次的复跑在 88°–92° 航向触发。

Position 复跑中，Fig. 17 的 PINDI 滚转和俯仰角速度 RMS 中位数为 4.01 / 4.01 °/s，原图为 4.07 / 4.10 °/s。WLS 从早期 Offboard 的 16.08 / 14.35 回到 20.81 / 17.55 °/s，原图为 20.32 / 19.41 °/s。四组航向误差仍同量级。本批固件在提交前构建，日志版本字段指向修改前的 `7bb15d62b7`。

### 早期 Offboard 对照的原版 MATLAB 结果

飞控 `5adf24f07c`。Experiment 2 在 Offboard 模式运行。下表是 Fig. 17 口径下的 Roll / Pitch / Yaw 角速度 RMS 中位数，单位为 °/s。每列含四种分配器各 100 次。

| 分配器 | 论文图 | 当前二阶 H₁，插件默认噪声 | 当前二阶 H₁，历史噪声 |
|---|---:|---:|---:|
| INV | 11.46 / 11.29 / 36.17 | 8.69 / 8.89 / 34.90 | 9.68 / 9.69 / 35.23 |
| WLS | 20.32 / 19.41 / 39.24 | 15.31 / 13.48 / 35.55 | 16.08 / 14.35 / 36.12 |
| DIR（DP_LPCA） | 18.91 / 20.59 / 39.64 | 12.60 / 12.55 / 36.15 | 13.54 / 13.49 / 36.54 |
| PCA（PINDI） | 4.07 / 4.10 / 42.15 | 0.86 / 0.86 / 39.49 | 3.81 / 3.81 / 39.88 |

两组当前配置中，PINDI 的 Roll/Pitch 角速度和姿态 RMS 均最低，四组 Yaw 角速度 RMS 同量级。恢复历史噪声后，PCA 的 Roll/Pitch 角速度 RMS 四分位距从 0.02 / 0.02 升至 0.10 / 0.09 °/s，论文值为 0.36 / 0.33 °/s。WLS 的 Roll/Pitch 中位数仍低于原图，WLS 参数换算的单变量对照见下文。

修正版的 $H_2$ 从 8 Hz 降至 1 Hz 时，Roll/Pitch RMS 从 4.47 / 6.92 升至 10.33 / 22.45 °/s。$H_2$ 旁路期间将二阶 $H_1$ 降至 8 Hz，复现中出现约 5.67 Hz 的 Yaw 振荡，切换后 6 s 的 Yaw 角速度 RMS 为 30.86 °/s，原补充日志为 35.10 °/s。舵效扫描仍在估计值 2 取得最低的误差范数中位数。时间常数扫描中，当前 0.09 / 0.10 s 的误差范数中位数为 12.06 / 119.54 °/s，原日志在 0.09 s 已达到 90.16 °/s。

### 早期统一 8 秒口径诊断

下列早期诊断按论文正文的 8 秒描述统一计算。新旧 ULog 都取每次触发后第 1–9 s，在 250 Hz 网格上线性插值，用机体系实测角速度减设定值，逐轴计算 RMS。欧拉角差包络到 ±180°。上文 Fig. 17 及正式对照图使用原版 MATLAB 工作流的 10 秒标记。

### 二阶 H₁ 和当前插件噪声的早期对照

飞控 `5adf24f07c`，当前插件 IMU 噪声。Experiment 1 的四阶段流程、修正时序和各参数扫描均完成。Experiment 2 四组各 100 次。下表是同一 8 秒口径的 Roll / Pitch / Yaw 角速度 RMS 中位数，单位为 °/s。

| 分配器 | 原始日志 | 当前二阶 H₁ |
|---|---:|---:|
| INV | 12.63 / 12.46 / 40.30 | 9.71 / 9.96 / 39.06 |
| WLS | 22.57 / 21.59 / 43.74 | 17.16 / 15.07 / 39.79 |
| DIR（DP_LPCA） | 20.92 / 22.95 / 44.13 | 14.08 / 13.97 / 40.41 |
| PCA（PINDI） | 4.10 / 4.13 / 46.95 | 0.86 / 0.86 / 44.03 |

PINDI 的 Roll/Pitch 角速度和姿态 RMS 仍最低，四组 Yaw 角速度 RMS 同量级。所有计分窗口均启用 rate INDI。WLS 的求解回退约占其样本的 0.37%，其余三组为 0%。

1. **外扰、滤波和航向振荡。** 启用 INDI 后 Roll/Pitch 跟踪误差下降，舵反馈置零后回升。$H_2$ 从 8 降至 1 Hz 时，当前 Roll/Pitch RMS 从 2.54 / 5.87 升至 9.67 / 22.17 °/s，原补充日志由 4.79 / 7.00 升至 10.43 / 22.17 °/s。实际 0.3 Hz 时，当前为 28.48 / 46.43 °/s，原补充日志为 28.64 / 46.26 °/s。二阶 $H_1$ 降到 8 Hz 且 $H_2$ 仍旁路时，当前再次出现约 5.7 Hz 的航向振荡，峰值约 62 °/s，切换后 6 s 的 Yaw 跟踪 RMS 为 24.29 °/s，原补充日志为 35.10 °/s。
2. **舵效失配。** 当前和原始扫描均在估计值为 2 时取得最低误差。当前估计值 1 / 2 / 3 的角速度误差范数中位数为 19.88 / 4.25 / 5.78 °/s，原日志为 20.41 / 7.24 / 7.99 °/s。估计值继续增大到 6 时，两组误差均上升。
3. **执行器时间常数。** 两组误差都随时间常数增加，并在相邻扫描工况中明显跃升。原日志在 0.09 s 时的误差范数中位数为 90.16 °/s。当前 0.09 s 为 10.94 °/s，补测 0.10 s 升至 78.31 °/s，仍维持高度。到 0.11 s 时，当前误差升至 168.69 °/s，垂向偏差超过 1 m。用 ULog 中分配命令 $u$ 和执行器状态 $s$，在连续 4 ms 样本上拟合 $s_k-s_{k-1}=w(u_k-s_{k-1})$，再用 $\tau=-\Delta t/\ln(1-w)$ 反算。原版和当前的 0.09 s 工况都得到 0.090 s。当前改用历史 IMU 噪声，及加上原日志约 79 s 的参数切换时刻，两次误差范数中位数均约为 12.05 °/s，误差跃升仍出现在较大的时间常数。

### Experiment 2 一阶 H₁ 对照

飞控 `c4805ce7f9`，当前默认 IMU。四组各 100 次。列为同一 8 秒口径的 Roll / Pitch / Yaw 角速度 RMS 中位数，单位为 °/s。

| 分配器 | 原始日志 | 一阶对照 |
|---|---:|---:|
| INV | 12.63 / 12.46 / 40.30 | 10.31 / 10.58 / 39.91 |
| WLS | 22.57 / 21.59 / 43.74 | 20.02 / 17.51 / 41.65 |
| DIR（DP_LPCA） | 20.92 / 22.95 / 44.13 | 15.52 / 15.64 / 41.10 |
| PCA（PINDI） | 4.10 / 4.13 / 46.95 | 0.85 / 0.85 / 44.20 |

PINDI 保持最低 Roll/Pitch 角速度和姿态 RMS。四组 Yaw 角速度 RMS 同量级，PINDI 数值最高。所有计分窗口均启用 rate INDI，WLS 的求解回退约占其样本的 0.32%，其余三组为 0%。

### WLS 单变量对照

三组当前 WLS 对照使用同一版一阶 H₁ 固件 `da8bd66ebf`，各取 100 次。原始日志也按相同口径取 100 次。列为 Roll / Pitch / Yaw 角速度 RMS 中位数，单位为 °/s。

| WLS 配置 | Roll / Pitch / Yaw |
|---|---:|
| 论文原始日志 | 22.57 / 21.59 / 43.74 |
| 当前归一化等权，默认 IMU | 3.68 / 3.59 / 41.50 |
| 当前归一化等权，历史 IMU | 5.48 / 5.35 / 43.57 |
| 论文权重，默认 IMU | 18.70 / 16.04 / 41.68 |

使用同一个当前求解器，仅换算目标函数权重就恢复了大部分 Roll/Pitch 差距。离线把旧 `wls_alloc_gen` 与论文目标的有界最小二乘解施加到相同指令上，残差一致到报告精度。当前 DF4 默认 IMU 与历史 IMU 的比较均保留了 PCA 的 Roll/Pitch 优势。

同一一阶 H₁ 固件下的四算法噪声对照各跑了 100 次。以 PCA 为例，默认 IMU 的 Roll/Pitch RMS 为 0.85 / 0.86 °/s，历史 IMU 为 4.03 / 4.03 °/s。完整对照见 `build/pindi-sitl/paper-figures` 和 `build/pindi-sitl/paper-figures-original-imu`。

### Experiment 1 一阶 H₁ 对照

1. **抗扰与反馈。** 在修正后的时序中，启用 INDI 后，当前 Roll/Pitch 角速度 RMS 从 27.24 / 32.15 降到 1.66 / 3.61 °/s，舵反馈置零后回升到 28.95 / 35.75 °/s。原补充日志同阶段为 27.97 / 32.51、4.24 / 5.36、29.33 / 36.04 °/s。实际 $H_2$ 从 8 降到 1 Hz 时，当前误差由 2.55 / 5.85 升至 9.67 / 22.16 °/s，原补充日志由 4.79 / 7.00 升至 10.43 / 22.17 °/s。降到真实 0.3 Hz 后，当前为 28.45 / 46.39 °/s，原补充日志为 28.64 / 46.26 °/s。截止频率的统计窗口从切换后 2 s 到下次切换前 0.5 s，按 250 Hz 取样。
2. **航向振荡定位。** 原补充日志在 $H_1$ 降到 8 Hz 时出现约 5.6 Hz 的机体系航向角速度振荡，$H_2$ 当时仍旁路。切换后 6 s 的 Yaw 跟踪 RMS 为 35.10 °/s，早期二阶 H₁ 诊断为 26.98 °/s，一阶对照为 0.87 °/s。外扰频率 0.4 Hz 下，二阶 8 Hz 与一阶 5.6 Hz 的相位约为 −4.04° 和 −4.08°。在 5.625 Hz，两者的增益约为 0.90 和 0.68，相位约为 −63° 和 −43°。将一阶降至 2.64 Hz 后，相位接近原值但增益降至 0.41。一阶对照取匹配外扰频段相位的设置。可用 `--two-pole-diagnostic /path/to/diagnostic.ulg` 把早期二阶验证日志加入航向图。
3. **执行器时间常数（Fig. 12）。** 当前误差随时间常数上升。归档 ULog `03_33_25.ulg` 中，旧 0.09 s 工况的误差范数中位数达到 90.16 °/s，仍维持高度并正常降落。当前 0.09 s 工况的中位数为 11.00 °/s。延长至 0.11 s 时，当前误差范数中位数升到 168.68 °/s，垂向位置误差峰值 1.90 m。明显恶化出现在不同的时间常数区间。
4. **舵效失配（Fig. 13）。** 通用分配器的弱轴阈值为 0.05。估计舵效为 2 时，航向系数 0.0482 N·m 被清零。复现配置保留非零舵效后，估计值从 3 降到 2 时，三轴角速度误差范数中位数从 5.77 降到 4.23 °/s，复现了低估一档的收益。当前估计值为 1 时中位数为 2.79 °/s，原日志最优值是 2。把一阶 H₁ 从 7 Hz 降到 3.3 Hz 再测，估计为 1 和 2 的中位数分别为 2.83 和 4.24 °/s。Fig. 12 和 Fig. 13 的纵轴用对数刻度。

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

脚本用 Offboard 固定水平位置，悬停高度为本地起飞点以上 2.5 m。关闭 OM-MPC 和加速度 INDI，打开 rate INDI，设置 `USER_PINDI_H1=1`、`IMU_DGYRO_CUTOFF=10`、`CA_TORQ_CUTOFF=10`、`MC_YAW_WEIGHT=1`。悬停稳定后打开舵扰动，再逐组切换分配器并触发方波。单独调试一组可加 `--methods INV`，分析对应日志时使用相同选项。

### 手动操作

1. 保持 DF4 定点悬停，先设 `MC_INDI_RATE_EN=1`、`MPC_INDI_ACC_EN=0` 和 `MPC_EN=0`，并设 `USER_PINDI_H1=1`、`IMU_DGYRO_CUTOFF=10`、`CA_TORQ_CUTOFF=10`、`MC_YAW_WEIGHT=1`。
2. 在 PX4 Shell 执行 `param set USER_DIST_MAG 0.13962634` 和 `param set USER_ADD_DIST 1`。8° 偏置按历史试验的归一化舵指令顺序施加；分配器指令范围从 ±20° 收到 ±12°。
3. 对四组分别执行 `param set CA_METHOD 3`（INV）、`7`（WLS）、`4`（DIR 对照组 DP_LPCA）、`6`（PCA）。每次切换后先等姿态稳定。
4. 每组执行 `param set USER_ADD_REF 1`。触发时捕获当前航向，依次保持基准、基准 +45°、基准 −45°、基准各 2 s。看到 `PINDI yaw square done` 后，执行 `param set USER_ADD_REF 0`，再开始下一组。只在 DF4 Classic 或 SIH SITL 的空中位置控制下触发。
5. 最后一组完成后执行 `param set USER_ADD_DIST 0` 并降落。

### 比较结果

对该架次的 ULog 运行分析脚本。默认飞行日志位于 `build/px4_sitl_default/rootfs/log`。

```sh
python3 Tools/simulation/pindi/experiment2.py --ulog path/to/flight.ulg > comparison.csv
```

比较窗口覆盖两个 ±45° 平台和各自的跟踪瞬态，共 4 s。分析脚本检查了两段实际航向设定值和舵面分配矩阵生效的算法。CSV 给出包络到 ±180° 的航向 RMS 误差、最大水平位置偏差、归一化力矩分配残差 RMS、至少一片舵达到分配约束的样本比例、求解 fallback 比例与 rate INDI 生效比例。论文箱线图每组有 100 次仿真，单架次结果仅对应一次四组比较。

### 早期快速验证记录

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

[PINDI 修正截止频率后的补充试验](https://github.com/mengchaoheng/PINDI#additional-validation-with-corrected-low-pass-cutoff-frequencies)
