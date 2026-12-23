> 历史记录。这里的路径、串口协议、PID 和操作命令不适用于当前飞控，请以 [工程首页](../README.md) 为准。
> [legacy/](../legacy/) 是旧代码参考，不是可烧录工程。旧控制器和混控的离线回归入口为 [run_legacy.ps1](../tests/run_legacy.ps1)。

# ToyFC：STM32F103C8T6 玩具四轴飞控

这是按你给的原理图写的独立轻量飞控固件，不是把 PX4 塞进 STM32F103。官方 PX4 的内存需求远超 STM32F103C8T6 的 64 KB Flash / 20 KB SRAM，无法直接运行；PX4 源码保留在同一工作区的 `../PX4-Autopilot`，用来参考算法和寄存器定义。

MCU 外设、时钟和引脚使用 **STM32CubeMX 6.18.1 + STM32CubeF1 1.8.7** 配置，CubeMX 生成的 HAL 初始化代码在 `cubemx/ToyFC/Core` 和 `cubemx/ToyFC/Drivers`；根目录 `CMakeLists.txt` 使用 Keil ARMCLANG 编译 CubeMX 生成的代码和 `src/` 应用层。

当前固件面向“能手动飞、能自稳、断联会停桨”的基础玩具四轴：

- 250 Hz 控制循环，手动油门 + 横滚/俯仰角度自稳 + 偏航角速度控制
- MPU-6500 经 I²C 读取，陀螺仪上电零偏校准，加速度计/陀螺互补滤波
- nRF24L01/nRF24L01+ 兼容收发：默认通过 nRF 发送传感器数据，可手动切换至遥控接收模式
- USART1 也可以改为接收同样的遥控包，方便没有遥控器时用 USB-TTL 调试
- TIM2 四路 24 kHz 电机 PWM；TIM3 四路 LED PWM（正常固件显示调试状态，电机测试固件镜像各通道）
- USART1/USART3 115200 波特率输出 5 Hz 遥测
- 150 ms 遥控超时停桨、IMU 异常停桨、过大倾角停桨、控制周期异常停桨、IWDG 看门狗
- 上锁/解锁状态机：必须油门为零、摇杆回中、机身接近水平并持续 1 秒才解锁

遥控接收模式中板载 nRF 只做接收端；要完全无线飞行，还需要另一个单片机/手柄按下面的协议发遥控包。没有遥控发射机时，可以先用串口遥控模式完成地面调试，或烧录专用的 `rf-telemetry` 固件通过 nRF 把 MPU-6500 数据发到 VOFA+。

## 目录

```text
ToyFC/
  src/                 固件源码
    app.c/.h           飞控应用入口（由 CubeMX 生成的 main.c 调用）
    flight.c/.h        纯算法：协议校验、状态机、姿态估计、PID、混控
    actuator.c/.h      PWM 占空比换算、逻辑电机到 PWM 通道的映射
    clock.c/.h         DWT 微秒时基和延时（系统时钟由 CubeMX 配置）
    board.c/.h         TIM2/TIM3 启停与比较值、安全输出门控、IWDG
    i2c.c/.h           PB6/PB7 软件 I²C
    mpu6500.c/.h       MPU-6500 初始化、零偏校准、数据读取与轴向映射
    rf24.c/.h          PB3/PB14/PB15/PB8/PB12 软件 SPI + nRF24L01/+ PRX
    uart.c/.h          基于 HAL 的 115200 中断收发与环形缓冲
    rc_uart.c/.h       USART1 遥控帧解析
    startup.c          ARMCLANG 向量表，对接 CubeMX 的 SysTick/USART 中断
    config.h           编译选项、轴向、电机映射、起始 PID 参数
  cubemx/
    generate.mxscript  CubeMX 无界面重新生成脚本
    ToyFC/
      ToyFC.ioc        CubeMX 工程配置（引脚、时钟、TIM2/TIM3、USART1/3）
      Core/            CubeMX 生成的初始化代码（含 main.c 的 USER CODE）
      Drivers/          CubeMX 复制的 STM32F1 HAL 和 CMSIS
  tests/               在 Cortex-M3 模拟器上执行的算法单元测试
  tools/
    rc_serial_test.ps1 用 Windows 串口发送 50 Hz 遥控帧的调试脚本
  cmake/
    armclang.cmake     CMake ARMClang/armlink 工具链文件
  CMakeLists.txt       CMake 构建定义（toyfc、flash、tests 目标）
  CMakePresets.json    nRF 遥测的 CMake 预设
  toyfc.sct            ARMCLANG 使用的 Flash/RAM 链接脚本
  build.ps1            兼容旧命令的 PowerShell 包装脚本（内部调用 CMake）
```

## 引脚和板上器件

下表来自原理图截图；固件按这个映射编写。

| 功能 | STM32F103 引脚 | 固件配置 |
|---|---|---|
| 电机 PWM1..4 | PA0, PA1, PA2, PA3 | TIM2 CH1..CH4，24 kHz，高有效 |
| LEDPWM1..4 | PA6, PA7, PB0, PB1 | TIM3 CH1..CH4，高有效 |
| MPU-6500 SCL / SDA | PB6 / PB7 | 软件 I²C，地址 0x68（AD0 接地） |
| nRF24 SCK / MISO / MOSI | PB3 / PB14 / PB15 | 软件 SPI mode 0；PB3 默认是 JTDO，需关闭 JTAG、保留 SWD |
| nRF24 CE / CSN | PB8 / PB12 | 普通推挽输出 |
| nRF24 IRQ | PA8 | 未使用（固件轮询 FIFO） |
| USART1 TX / RX | PA9 / PA10 | 115200 8N1；遥测 + 可选串口遥控 |
| USART3 TX / RX | PB10 / PB11 | 115200 8N1；遥测镜像 |
| SWD | PA13 / PA14 | 保留，可经 H1 烧录和调试 |
| 外部晶振 | PD0 / PD1 | 8 MHz，PLL ×9 = 72 MHz |

原理图里还有：

- SPL06-001 气压计接在同一组 I²C 上，当前固件没有使用它，所以没有定高能力。
- PA5（ADC）接 VBAT 的 R6/R7 10 kΩ 分压，当前固件没有使用 ADC 做低电告警。
- USB-C 数据线没有接到 MCU，只能取电；烧录用 H1 的 SWD。

## 飞行控制约定

机体坐标系：X 向前，Y 向左，Z 向上。

- 横滚 `roll` 为正：右侧下沉。
- 俯仰 `pitch` 为正：机头抬起。
- 偏航 `yaw` 为正：机头向右。
- MPU-6500 默认假设：芯片正面朝上，X 箭头指向机头，Z 箭头向上。如果实际安装方向不同，修改 `src/config.h` 的 `IMU_M00..IMU_M22` 旋转矩阵并保持右手系。
- 逻辑电机顺序：M1 左前、M2 右前、M3 右后、M4 左后；默认对应 PWM1..PWM4。若板上电机接线顺序不同，修改 `MOTOR_PIN_FL/FR/RR/RL`。
- 从上往下看，螺旋桨转向应为：M1 左前顺时针、M2 右前逆时针、M3 右后顺时针、M4 左后逆时针。装桨前先用 `-MotorTest` 核对。

`config.h` 中的 PID 只是小四轴的保守起点，不是经过实机调参的最终参数。必须按你的机架、820 空心杯电机、电池和桨逐步调。

## CubeMX 配置（改时钟、引脚或外设时用）

用 STM32CubeMX 6.18.1 打开：

```text
C:\Users\28747\Documents\BOOK\ToyFC\cubemx\ToyFC\ToyFC.ioc
```

当前 `.ioc` 已经按原理图配置好：

- **RCC**：PD0/PD1 外接 8 MHz HSE 晶振，PLL ×9 → SYSCLK/HCLK 72 MHz；APB1 /2 = 36 MHz，定时器时钟 72 MHz；APB2 /1 = 72 MHz；ADC 分频 /6（预留给 PA5 电池检测）。
- **SYS**：Serial Wire（PA13 SWDIO、PA14 SWCLK），释放 PB3 给 nRF SCK。
- **TIM2**：CH1..CH4 PWM Generation，PA0..PA3，Prescaler=0，Period=2999（72 MHz / 3000 = 24 kHz），PWM1、高有效、Pulse=0、自动重装载预装载。
- **TIM3**：CH1..CH4 PWM Generation，PA6/PA7/PB0/PB1，Prescaler=0，Period=2999，用于 LEDPWM1..4。
- **USART1 / USART3**：异步 115200 8N1，TX/RX 分别为 PA9/PA10 和 PB10/PB11，NVIC 全局中断已启用。
- **GPIO**：PB6/PB7 为开漏 GPIO（I2C_SCL/I2C_SDA，初始高）；nRF 引脚标为 NRF_SCK(PB3)、NRF_MISO(PB14)、NRF_MOSI(PB15)、NRF_CE(PB8)、NRF_CSN(PB12)、NRF_IRQ(PA8)。

在 CubeMX 里改完配置后点击 **Project → Generate Code** 即可重新生成 `cubemx/ToyFC/Core` 和 `Drivers`。也可以用无界面脚本：

```powershell
cd 'C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeMX'
.\jre\bin\java.exe '-Djavax.net.ssl.trustStoreType=WINDOWS-ROOT' `
    -jar .\STM32CubeMX.exe -q 'C:\Users\28747\Documents\BOOK\ToyFC\cubemx\generate.mxscript'
```

再生时注意：

- `Core/Src/main.c` 的 USER CODE 区里有 `#include "app.h"` 和 `toyfc_app_main();`，CubeMX 重新生成会保留它们；不要手动删除或覆盖整份 `main.c`。
- 飞控应用逻辑都在根目录 `src/` 下，CubeMX 不会改这些文件。`src/board.c`、`i2c.c`、`rf24.c` 使用 CubeMX 生成的引脚标签宏，改引脚时请保留标签。
- I²C 和 nRF 的 SPI 是软件实现，所以 CubeMX 中它们配置成 GPIO；不要把它们切到硬件 I2C1/SPI2，否则驱动需要重写。
- `cubemx/ToyFC/CMakeLists.txt`、`cmake/`、`startup_stm32f103xb.s` 是 CubeMX 给 GCC 模板生成的，根目录构建不使用它们；实际固件一律使用根目录 `CMakeLists.txt` 和 `CMakePresets.json`（ARMCLANG）。
- CubeMX 6.18.1 在导入这个 F1 配置时可能提示未使用的 MCO/USB 频率或 `VP_RIF_VS_RIF1` 虚拟引脚。只要生成成功，检查 `Core/Src/main.c` 仍然是 HSE + `RCC_PLL_MUL9` + APB1 /2 即可。
- 如果以后在 CubeMX 新增 ADC、I2C、DMA 等外设，记得在根目录 `CMakeLists.txt` 的 `TOYFC_HAL_SOURCES` 里加入对应的 HAL 源文件。

## VS Code 编译和烧录

用 VS Code 打开 `ToyFC` 根目录。每次默认编译都复用 `build`，唯一的烧录文件为 **`build\toyfc.hex`**。默认固件为 `rf-telemetry`，通过板载 nRF 发送 MPU-6500 数据，电机强制关闭。

- **Ctrl+Shift+B** 编译当前源码，等待终端显示 `Firmware (rf-telemetry)`。
- **终端 → 运行任务 → ToyFC: 编译并烧录 nRF 遥测（电机锁定）** 会先编译，再通过 ST-Link 写入、校验、复位。编译失败会停止，不会烧录旧文件。
- 使用 STM32 One-Click Program 时，工作区设置将固件搜索限制在 `build`。旧列表若仍显示已移走的文件，运行 `Developer: Reload Window` 清除插件缓存。

ST-Link 接 H1（1=GND，2=SWCLK，3=SWDIO，4=3.3V）。板子与 ST-Link 共地，复位后保持静止至 D2 亮起。

VS Code 终端中的等效命令如下。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\build.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File .\build.ps1 -RfTelemetry -Flash
```

构建脚本优先使用 STM32Cube 扩展下的 CMake 和 Ninja，再查找 PATH。编译器为 `C:\keil5\ARM\ARMCLANG\bin` 下的 Arm Compiler 6。CMake 预设只保留 `rf-telemetry`。需要切换模式时，给 `build.ps1` 显式传入下表参数。它们会替换同一个 HEX，终端会打印模式名。自动烧录参数 `-Flash` 只接受锁电机的 nRF 遥测模式。

| 参数 | 功能 | 电机 |
|---|---|---|
| 无参数或 `-RfTelemetry` | nRF 发送传感器数据 | 关闭 |
| `-LockedRf` | nRF 接收遥控 | 关闭 |
| `-UartRc` | USART1 接收遥控，跳过 nRF | 关闭 |
| `-EnableMotors` | nRF 接收遥控 | 由状态机控制 |
| `-EnableMotors -UartRc` | USART1 接收遥控 | 由状态机控制 |
| `-MotorTest` | 依次测试各电机，仅限拆桨 | 10% 占空比 |

## LED 调试状态

正常固件用板载 D1..D4（LEDPWM1..4）直接显示运行状态，不需要串口或遥控器也能判断：

| LED | 引脚 | 状态含义 |
|---|---|---|
| LEDPWM1 / D1 | PA6 | **心跳**：1 Hz 闪烁（亮 500 ms、灭 500 ms），表示主循环正在运行；上电校准期间常亮，校准失败重试时翻转 |
| LEDPWM2 / D2 | PA7 | **IMU 正常**：MPU-6500 已检测且陀螺仪校准成功时常亮；不亮表示 IMU 缺失或校准未通过 |
| LEDPWM3 / D3 | PB0 | **通信链路**：RC 固件中灭 = 未初始化、慢闪 = 等遥控包、常亮 = 150 ms 内收到合法包；`rf-telemetry` 固件中慢闪 = 发送已初始化但远端未回 ACK，常亮 = 收到远端 ACK |
| LEDPWM4 / D4 | PB1 | **解锁状态**：灭 = LOCKED；慢闪 = READY；快闪 = HOLD（正在保持解锁）；常亮 = ARMED |

例如上电保持静止约 1 秒后，正常应看到：D1 每秒闪一次、D2 常亮；若 nRF 没有发射机，D3 慢闪；D4 熄灭（未解锁）。收到有效遥控并回中保持后，D4 会从慢闪变快闪，1 秒后常亮，表示已解锁。

状态灯使用约 25% PWM 占空比（`src/config.h` 里的 `STATUS_LED_ON=250`，最大 1000）降低平均电流；如果太暗可以调到 `350`～`500`，但不要让普通 LED 长时间满占空比直连 GPIO。`MOTOR_TEST` 电机测试固件是例外：四个 LED 会镜像当前测试的 PWM 通道输出。

## nRF 远程传感器数据（VOFA+ FireWater）

`rf-telemetry` 固件让板载 nRF24L01/+ 作为专用 PTX 发送端，把 MPU-6500 校准后的姿态和六轴数据通过远端 nRF AT/PRX 接收模块送到 VOFA+。此模式下 nRF 不再接收遥控包，电机输出被强制关闭，适合先验证无线传感器数据。

### 和接收端配置的对应关系

本固件按你提供的可用 `flycontrolai/App/NRF24L01.c` 和 `remote.c` 中的 `wireless_printf()` 配置：信道 0、2 Mbps、0 dBm、32 字节包、16 位 CRC，并在每次发送时从 PRX 切到 PTX 再切回 PRX。

| 参数 | 本固件发送端（PTX） | 远端 AT 模块（PRX） |
|---|---|---|
| 通讯频率 | 信道 0 = 2.400 GHz | 2.400 GHz |
| 空中速率 | 2 Mbps（RF_SETUP=0x0F） | 2 Mbps |
| 发射功率 | 0 dBm | 0 dBm（模块配置） |
| 低噪声放大 | RF_SETUP bit0=1 | 开启 |
| CRC | 16 位（2 字节） | 16 位 CRC |
| `TX_ADDR` | `0x33,0x33,0x33,0x33,0x33` | 本地接收地址0 = `0x33,0x33,0x33,0x33,0x33` |
| `RX_ADDR_P0` | `0x34,0x43,0x10,0x10,0x01` | 目标地址 = `0x34,0x43,0x10,0x10,0x01` |
| 有效载荷 | 32 字节：`[长度][最多31字节 ASCII][0填充]` | 模块去掉长度字节和填充，把 ASCII 原样送到串口 |
| 自动应答 | pipe 0 请求 ACK，500 µs × 10 次重发 | 是否回 ACK 取决于模块；实测不回 ACK 也正常转发数据 |

上述地址组合沿用本板已验证的单向遥测配置。发送端实测 ACK 计数为 0，MAX_RT 仍会增长。可通过当前 build/toyfc.map 定位 g_rf_tx_debug 和 s_tlm_queue，检查发送计数和最近的载荷。远端是否收到请单独核对。

### 数据格式和 VOFA+ 设置

保持和可用 `wireless_printf()` 相同的成帧方式：每 32 字节射频包的第 0 字节是本包有效 ASCII 长度（1..31），第 1 字节开始是最多 31 字节的 ASCII 数据，剩余字节补 0。超过 31 字节的文本会自动拆成连续多个射频包；远端模块去掉长度字节、零填充，只把有效 ASCII 依次输出到 UART，所以 VOFA+ 收到的是连续的纯文本 FireWater 流。

默认 `RF_GYRO_ONLY=1`，每 100 ms 发送一行 `gx,gy,gz\r\n`。每列都是扣除开机零偏后的角速度，单位 °/s，保留三位小数。直接绘制三列，不再除以 10。小数位用于观察量化和噪声，固件不会把小值强制置零。

```text
0.040,-0.056,0.011
-0.021,0.005,0.134
```

开机保持静止，D2 亮起后观察三轴均值。校准使用 256 个样本，按轴计算零偏并在读取时扣除。每次复位都会重算。这项校准不改变横滚、俯仰的水平基准。

在 `src/config.h` 把 `RF_GYRO_ONLY` 改为 `0` 后重新编译烧录，可恢复原八列格式 `roll_ddeg,pitch_ddeg,gx_dps10,gy_dps10,gz_dps10,ax_mg,ay_mg,az_mg`，角度和角速度乘 10，加速度单位 mg。

VOFA+ 选择 **FireWater**，远端 nRF 接收器用 **COM3，9600，8N1，无流控**。飞控本机的 USART1/3 调试口仍为 115200。

### 构建、烧录和观察

```powershell
cmake --preset rf-telemetry
cmake --build --preset rf-telemetry
# 或：powershell -ExecutionPolicy Bypass -File .\build.ps1 -RfTelemetry
```

烧录 `build\toyfc.hex`，拆桨、上电后保持板子静止约 1 秒：

- D2 常亮：MPU-6500 检测和陀螺仪校准成功，数据开始从 nRF 发出。
- D3 常亮：发送正在持续完成（即使模块不回 ACK，发送包完成后也常亮）；D3 慢闪：发送已初始化但还没完成首包，或发送中断；D3 灭：nRF 初始化失败。
- D1 闪烁：主循环运行；D4 熄灭：电机锁定，`rf-telemetry` 不允许解锁电机。

如果 VOFA+ 没有数据，先确认 D2 是否常亮、D3 是否常亮；再确认远端模块的 COM3 波特率是 9600、模块处于透传模式并且本地接收地址是 `0x33,0x33,0x33,0x33,0x33`。远端模块必须按 `[长度][ASCII][补零]` 的格式解析 32 字节射频包并输出 ASCII；如果换成不解析长度字节的纯透传模块，需要改回直接发送原始 ASCII 32 字节包。

## 首次上电和调试顺序

### 1. 先烧安全锁电机版

烧 `-LockedRf` 或 `-UartRc` 锁电机版，拆掉桨，先只上 3.3V USB-TTL（或稳定电源）。

USART1（PA9 TX）和 USART3（PB10 TX）都会以 115200 8N1 输出启动信息和遥测。用 USB-TTL 时：

- USB-TTL 的 RX 接板子 USART1_TX / USART3_TX。
- USB-TTL 的 GND 接板子 GND。
- 如果要用串口发遥控帧，USB-TTL 的 TX 接板子 USART1_RX（PA10）。

启动时保持机身静止约 1 秒。正常会看到：

```text
BOOT ToyFC
CAL keep still
CAL ok
LINK RF24                  # 或 LINK UART / RF24 missing: locked
T,200,0,0,0,-1,0,0,0,0,1,1
```

如果提示 `CAL retry`，说明检测到抖动或加速度模长异常：把板子放平放稳、检查 IMU 焊接，再等下一次校准。如果 `IMU missing`，固件会一直保持电机锁死，检查 PB6/PB7 和 MPU-6500 的 3.3V/接地。

遥测格式（5 Hz，一行一条）：

```text
T,uptime_ms,mode,roll_ddeg,pitch_ddeg,rx_age_ms,m0,m1,m2,m3,imu_ok,link_ok
```

- `mode`：0=LOCKED，1=READY，2=HOLD（解锁保持中），3=ARMED。
- `roll_ddeg/pitch_ddeg`：角度 ×10，例如 `-123` 表示 -12.3°。
- `rx_age_ms`：最近一次合法遥控包距今毫秒；`-1` 表示从未收到。
- `m0..m3`：控制算法算出的逻辑电机占空比，单位千分比（800 = 80%）。
- `imu_ok`：MPU 可读且已校准；`link_ok`：nRF 初始化成功（串口模式固定为 1）。

### 2. 核对 IMU 方向

在安全锁电机版下，手动倾斜板子，观察遥测角度符号：

- 右侧下沉：`roll_ddeg` 应变为正；左侧下沉为负。
- 机头抬起：`pitch_ddeg` 应变为正；机头向下为负。
- 绕 Z 轴向左转：内部陀螺 Z 为正；遥控偏航正方向是机头向右，因此遥控 `yaw=+100` 时算法目标是从左向右的转动。

如果方向不对，先改 `config.h` 的 IMU 矩阵，再重新验证；不要直接带桨试飞。

### 3. 拆桨做电机测试

```powershell
powershell -ExecutionPolicy Bypass -File .\build.ps1 -MotorTest
```

烧录后上电池（或限流电源），拆掉所有桨。串口会依次打印 `TEST 10%: M1 FL / PWM1` 等，每个通道转 1 秒、停 1 秒，同时对应 LEDPWM 镜像（除非编译时 `-DisableLeds`）。

检查：

- 通道顺序和 `PWM1..4` 是否一致；
- 每个 AO3400A 低边开关是否都能关断；
- 对应电机转向和最终桨的转向是否匹配；820 电机可对调电机线或装相反桨。

### 4. 串口无桨联调状态机

先烧 `-UartRc` 锁电机版，用 USB-TTL 接 USART1，在 `ToyFC` 目录运行：

```powershell
# 只打印编码示例，不需要硬件
powershell -ExecutionPolicy Bypass -File .\tools\rc_serial_test.ps1 -DryRun -Arm -Throttle 30 -Roll 20

# 实际发送：先 0.3 秒回中上锁，再 1.2 秒回中解锁保持，然后发目标命令
powershell -ExecutionPolicy Bypass -File .\tools\rc_serial_test.ps1 `
    -Port COM5 -Arm -Throttle 30 -Roll 20 -Pitch 0 -Yaw 0 -Seconds 5
```

脚本默认 50 Hz，发送前丢弃接收缓冲，结束时尽力发送回中上锁帧。`-Throttle` 默认 0，建议从 `0` 开始，依次测试 `-Arm`、解锁状态 `mode=3`、电机计算值 `m*`，再逐渐增加油门和舵量。此模式配合 `-EnableMotors -UartRc` 可做系留/低油门实机调试。

### 5. 准备无线接收端

默认 `-EnableMotors` 版本使用板载 nRF24L01/nRF24L01+ 作为 PRX（pipe 0），只使用两代芯片都支持的 1 Mbps 功能（原版 nRF24L01 不支持 250 kbps）。参数必须和发射机完全一致：

| nRF24L01/+ 参数 | 值 |
|---|---|
| RF channel | 76（2476 MHz） |
| 速率 / 功率 | 1 Mbps / 0 dBm（RF_SETUP=0x06） |
| CRC | 2 字节，EN_CRC=1 |
| 自动应答 / 重发 | 关闭（EN_AA=0，SETUP_RETR=0） |
| 地址宽度 | 5 字节 |
| 接收 pipe | pipe 0，固定载荷 9 字节 |
| 地址字节（写入 LSByte first） | `54 46 43 38 37` |

遥控包固定 9 字节：

| 字节 | 含义 |
|---|---|
| 0 | 帧头 0xA5 |
| 1 | 帧头 0x51 |
| 2 | 包序号 seq（uint8，递增回绕） |
| 3 | 油门 throttle（0..100） |
| 4 | 横滚 roll（int8，-100..100） |
| 5 | 俯仰 pitch（int8，-100..100） |
| 6 | 偏航 yaw（int8，-100..100） |
| 7 | 解锁请求 arm（0 或 1） |
| 8 | CRC-8，多项式 0x07，初值 0，覆盖字节 0..7 |

接收端只接受序号前进 1..127 的包，重复或过旧的包会被丢弃。150 ms 没收到合法包就立即停桨并回到 LOCKED，即使下一包 arm=1 也必须重新走回中 + 1 秒解锁流程。

`tools/rc_serial_test.ps1 -DryRun` 会打印几帧示例；把同样的 9 字节写到 nRF 发射 payload 即可做最小发射机。注意，nRF24 链路没有加密、认证和抗恶意干扰能力，仅适合玩具/实验环境。

### 6. 装桨前的最后检查

1. 确认 `-UartRc` 或 nRF 接收通路能持续让遥测的 `rx_age_ms` 小于 150；断开链路后 `mode` 变为 0 且 `m*` 全为 0。
2. 确认遥测 IMU 三轴方向正确，解锁时不会因为倾角/摇杆不为零而被拒绝。
3. 确认四个电机通道、转向、桨叶方向。
4. 先低油门、系留或限流电源试转；PID 参数从 `config.h` 调整，每次小步改，观察振荡。首次离地建议在有保护的空间和低油门短时悬停，不要直接高油门。

## 原理图审查提醒

下面两点是截图里能直接看到的硬件风险，建议在带电带桨前处理：

1. **电机缺少续流二极管**：每个电机从 VBAT 接到 AO3400A 漏极，源极接地，栅极由 PA0..PA3 经 22 Ω 驱动、10 kΩ 下拉。感性负载关断时漏极会出现高于 VBAT 的反峰。原理图里只有 100 nF 电容，没有续流二极管；建议每个电机并联一个肖特基二极管，阳极接 MOSFET 漏极（电机负端），阴极接 VBAT。否则 MOSFET 可能被反峰击穿。
2. **LED 没有可见的串联限流电阻**：D1..D4 从 LEDPWM 引脚到 GND。若不是自带限流电阻的 LED，请每路串 330 Ω～1 kΩ，或先使用 `-DisableLeds` 编译并不要依赖 LED 指示。状态灯虽然默认只用约 25% PWM 占空比，但峰值电流仍由 GPIO 直接承担，不能替代串联限流电阻。

另外，nRF24L01+ 模块建议靠近 VCC/GND 加 10 µF 去耦；带 PA/LNA 的模块峰值电流更大，要确认 TPS631000 的 3.3 V 供电和电池能承受。当前原理图没有把 USB-C 的数据线接到 MCU，所以只能通过 SWD 或 UART 调试。

## 测试

```powershell
cmake --preset rf-telemetry
cmake --build --preset rf-telemetry --target tests
# 或：ctest --test-dir .\build --output-on-failure
# 或：powershell -ExecutionPolicy Bypass -File .\tests\run_tests.ps1
```

测试用 ARMCLANG 编译 `flight.c`、`actuator.c` 和测试程序成 Cortex-M3 ELF/BIN，再用 Unicorn 执行真实编译出的指令。覆盖 CRC/帧校验、序号回绕、解锁状态机、超时与传感器故障停桨、姿态符号、三轴混控方向、输出饱和限制、异常姿态保护，以及逻辑电机到 PWM 通道的映射和占空比/限幅换算。测试依赖仅用于构建目录的 `build\pydeps`，不属于固件镜像。CubeMX/HAL 生成代码通过 ARMCLANG 链接、向量表/符号检查和生成配置审阅验证，测试不在 Unicorn 中模拟 STM32 外设寄存器。

实测锁电机遥测固件已通过 ST-Link 写入并校验。板载 nRF 发送计数持续增加，远端可接收三轴陀螺仪数据。

尚未在实物板上验证：I²C 时序裕量、nRF 实际收发距离、陀螺振动噪声、电机转向与 PID 实飞稳定性。需要按上面的步骤逐项确认后再装桨。

## 与 PX4 源码的关系

- `../PX4-Autopilot` 是官方仓库 `main` 当前提交 `b4c70e9a582a5aada7eacc32cb138436a4372da2` 的完整源码树；主仓库已校验，子模块目前没有初始化检出。
- 该板是 64 KB Flash / 20 KB SRAM 的 STM32F103C8T6，不能直接承载 PX4 完整飞控栈；若目标是真正跑 PX4，需要换 STM32F4/F7/H7 等满足 PX4 内存和外设要求的硬件。
- ToyFC 是独立实现，只借鉴了 PX4 的 MPU-6500 寄存器定义/初始化思路；不是 PX4 的板级 target，也没有 PX4 的 uORB、commander、EKF、日志等模块。

当前不包含：定高/气压计融合、GPS、返航、失控自动降落、磁力计、OSD、黑匣子、拍照/云台、遥控器固件、蜂鸣器。对玩具四轴来说，先让姿态环、安全停桨和通信链路稳定，再考虑加这些功能。

