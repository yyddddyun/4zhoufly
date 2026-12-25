# ToyFC · STM32F103 四轴飞控

用 VS Code 打开 **ToyFC** 文件夹。只看当前工程：`src/` 是飞控，`../ToyRC/` 是遥控器，`legacy/` 是不参与编译的历史代码。控制器借鉴 PX4 的分层思路，不依赖 PX4。

## 本机 1S 手动版 · 三个状态

| 唯一亮灯 | 状态 | 操作 |
| --- | --- | --- |
| LED1 | 锁定 | 上电默认；AUX2 立即停机，或落地确认满 3 秒后上锁 |
| LED2 | 解锁 | 机身近水平、四轴回中，长按 AUX1 满 2 秒再松开。**松键后四路升至 5% PWM** |
| LED3 | 急停 | AUX3 或 AUX4，锁存到复位。松键后先复位遥控器，再复位飞控 |

解锁后保持怠转。左杆首次上推不足有效行程的 20% 时直接控油门，此时松杆回怠转。**首次达到 20%（升降通道 64）且高度有效时，不等回中就接入垂速 PID**。公共油门从上一拍开始平滑衔接，姿态修正不延迟。之后上推爬升、下拉下降，满杆 ±1 m/s；每次回中锁存一次当前高度。退回 20% 以下不再切回起飞手动油门，重新解锁后才重置。左杆左右偏航，右杆前后俯仰、左右横滚。没有水平定位。

**落地停机**：手动降落，落地后保持左杆下拉，满足[落地条件](docs/guide.md#1s-手动自稳与定高)连续 3 秒后四路清零、LED1 亮。未上锁前回中会取消计时、恢复定高。无法确认落地时按 AUX2 停机。下一次起飞必须重新解锁。

**解锁后不再因倾角超过 50° 自动停机。翻扣后电机仍可能转动，应立即按 AUX3 或 AUX4 急停。** 失联、姿态或控制无效、控制超时或 PWM 故障仍会切断输出并上锁，不会当成急停。

本版不采电池电压，无低压保护、起飞倒计时、离地确认、自主降落或四灯闪码。**需独立监测电池，防止过放**。

## VS Code 只生成一份固件

1. 改 [src/pid_tuning.h](src/pid_tuning.h) 或 [profiles/manual_1s.json](profiles/manual_1s.json) 后保存。
2. 用底栏「生成」或 **Ctrl+Shift+B**。两者都使用 [stlink 预设](CMakePresets.json)，同一套 CMake、Ninja、ArmClang，同一个 [build/toyfc.hex](build/toyfc.hex)。命令行入口为 `powershell -ExecutionPolicy Bypass -File .\build.ps1`。
3. [build/toyfc.info](build/toyfc.info) 列出 HEX 的 SHA-256、悬停基准和 PID。底栏 **Program 只烧录，不编译**。编译失败不要烧录，上一次的 HEX 可能还在。编译不连接硬件。

`hold_base_permille` 是悬停基准 B（千分比），与切换门槛独立。定高闭环接入完成后，**公共油门 B+H 限制在 100～800‰**（[drive.c](src/drive.c) 的 `HOLD_MIN` 和 `HOLD_MAX`）。例如 B=350‰ 时，垂速 PID 加辅助修正合计可用 −250～+450‰。再叠加横滚、俯仰、偏航，单路仍可到 0～100%。公共油门限幅不适用于怠转、手动油门或停机。倾角超过 45° 时保留原有降油门上限。[混控细节](docs/guide.md#1s-手动自稳与定高)。**可能损失高度，不保证翻正。**

## 改代码看这里

- **参数**：[PID 增益](src/pid_tuning.h) · [怠转和 PWM 范围](profiles/manual_1s.json) · [机身轴与电机编号](src/config.h)
- **定高和姿态采集**：默认以 50 Hz [记录](src/pid_trace.c)定高时首次持续打右杆至少 80 ms 后回中前后的数据，也可切换为 250 Hz 姿态记录。VS Code 运行「ToyFC: nRF 定高 / 姿态 PID 采集（串口只读，停机回传）」。默认接收模块 9600 8N1，停机后由[接收脚本](tools/pid_radio.py)保存 CSV。详见[操作与字段](docs/guide.md#nrf-定高--姿态-pid-采集)。
- **定高调参**：[pid_tuning.h](src/pid_tuning.h) 中 `vz_pid` 是垂速内环，I 只在回中定高时累积。`vz_release_per_s` 管上推收杆减油速度，`vz_brake_ff` 管下降收杆前馈，`xy_vz_lead_s` 管横移定高时的竖直加速度反馈。任一设 0 可单独关闭，均不改变高度锁存点。
- **偏航**：[角速度内环](src/cascade.c) 仅偏航用 rad/s，横滚、俯仰仍用 °/s。[混控](src/drive.c) 在下降收杆时分拍恢复因低油门受限的航向纠偏（`yaw_release_per_s`），不延迟主动打偏航杆。某路超出 PWM 范围时等比例收小三轴差速。大偏航修正可能让一对电机降到零。
- **250 Hz 主循环**：[bench.c](src/bench.c) → [手动油门、定高和混控](src/drive.c) → [TIM2 输出](src/drive_pwm.c)
- **气压计**：本板 SPA06-003 默认 50 Hz、8 倍硬件过采样，温度 16 Hz。调速只改 [spl06.h](src/spl06.h) 中的 `SPA_PRESSURE_HZ`（50、100 或 200）。每 4 ms 用竖直加速度预测高度和垂速，每次新气压到达时再修正。实际速率看 [SWD 快照](docs/guide.md#如何看实测结果)。
- **电机 PWM 40 kHz**：M1～M4 共用 TIM2（PA0～PA3），[CubeMX](cubemx/ToyFC/ToyFC.ioc) 设 PSC=0、ARR=1799，[PWM_COUNTS](src/config.h) 为 1800。占空比指令仍为 0～1000‰，与 LED 的 TIM3 独立。
- **遥控**：[协议](src/rc_packet.h) → [按键、三态和目标四元数](src/remote.c)
- **闭环**：[姿态](src/attitude.c) + [高度与垂速](src/vertical.c) → [姿态 P / 角速度 PID、高度 P / 垂速 PID](src/cascade.c) → [四路分配](src/control_tick.c)

[遥控与调试详解](docs/guide.md) · [台架记录](docs/bench.md) · [遥控器工程](../ToyRC/README.md)
