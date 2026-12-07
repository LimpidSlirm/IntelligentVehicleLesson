# IntelligentVehicleLesson

TC264 智能小车课程工程，包含双轮电机控制、编码器速度反馈、PID 控制、按键输入和裸机应用层代码。

This repository contains the course project for a TC264 intelligent vehicle. It includes dual-wheel motor control, encoder feedback, PID speed control, key input, and bare-metal application code.

## 项目概览 | Overview

本项目采用裸机周期任务和模块化接口，不依赖 RTOS。控制链路大致如下：

```text
按键或应用命令
    ↓
目标速度
    ↓
编码器反馈 → 左右轮速度 PID
    ↓
电机 PWM 和方向输出
```

The project uses a modular bare-metal design with periodic tasks and does not depend on an RTOS:

```text
Keys or application commands
    ↓
Target speed
    ↓
Encoder feedback → Left/right speed PID
    ↓
Motor PWM and direction output
```

## 硬件信息 | Hardware

当前工程面向 Infineon AURIX TC264 平台，使用双轮直流电机、增量编码器和电机驱动器。

The project targets the Infineon AURIX TC264 platform with two DC motors, incremental encoders, and a motor driver.

已验证的硬件映射如下：

The verified hardware mapping is:

| 功能 / Function | 映射 / Mapping |
|---|---|
| 左轮电机 / Left motor | P02.4 / P02.5 |
| 右轮电机 / Right motor | P02.6 / P02.7 |
| 左轮编码器 / Left encoder | TIM5，P10.3 计数，P10.1 方向 |
| 右轮编码器 / Right encoder | TIM6，P20.3 计数，P20.0 方向 |
| KEY3 | P11.2 |
| KEY4 | P11.3 |
| 舵机 PWM / Servo PWM | P33.9，50 Hz |

电机接口使用 A/B 双输入 H 桥逻辑。修改硬件映射前，请先核对驱动板、原理图和实际接线。

The motor interface uses dual-input A/B H-bridge logic. Verify the driver board, schematic, and physical wiring before changing the mapping.

## 目录结构 | Directory Structure

```text
code/
    app.c/.h                 应用逻辑 / Application logic
    motor.c/.h               电机驱动 / Motor driver
    speed.c/.h               速度控制 / Speed control
    chassis.c/.h             底盘接口 / Chassis interface
    servo.c/.h               舵机接口 / Servo interface
    pid.c/.h                 PID 算法 / PID algorithm
    key.c/.h                 按键模块 / Key module
    led.c/.h                 LED 模块 / LED module
    vision.c/.h              图像算法：Otsu/二值化/开运算/边线 / Vision algorithms
    app_config.example.h     本地配置模板 / Local config template
    app_config.h             本地配置（不入库）/ Local config (untracked)
    motion.h                 运动接口 / Motion interface

user/
    cpu0_main.c/.h           CPU0 入口 / CPU0 entry
    cpu1_main.c/.h           CPU1 入口 / CPU1 entry
    isr.c/.h                 中断服务 / Interrupt service routines
    isr_config.h             中断配置 / Interrupt configuration

tools/vision_lab/            图像算法验证台（本地工具，不入库）/ Vision algorithm lab (local only)
    vision/vision.c/.h       算法真源，改算法只改这里 / Algorithm source of truth
    sync_to_firmware.py      单向同步到 code/ / One-way sync into code/
    img/                     示例图库 / Sample image set

build_headless.bat           无界面编译 / Headless build
flash.bat                    编译并烧录 / Build and flash
```

第三方库和芯片支持文件不在本仓库的课程代码范围内。不要直接修改第三方库文件。

Third-party libraries and chip support files are outside the course code scope. Do not modify third-party library files directly.

## 编译 | Build

在 Windows 命令提示符或 PowerShell 中进入仓库根目录，执行：

From a Windows Command Prompt or PowerShell, run:

```bat
build_headless.bat
```

编译前请确认 TASKING 工具链和工程所需环境已经安装并配置。成功时应看到构建完成且没有 error；warning 也应尽量处理。

Make sure the TASKING toolchain and the required project environment are installed and configured. A successful build should finish without errors; warnings should also be investigated whenever possible.

## 烧录 | Flash

确认开发板已经连接，并检查电源、USB/调试器和电机驱动器接线，然后执行：

Connect the board and check the power, debugger, and motor-driver wiring before running:

```bat
flash.bat
```

烧录完成后，应确认编程、校验和 Flash 匹配均成功。第一次上电测试时，建议让驱动轮离地。

After flashing, verify that programming, verification, and Flash matching all succeed. Keep the drive wheels off the ground during the first power-on test.

## 本地配置 | Local Configuration

WiFi 账号、上位机 IP 和工具链路径**因机器而异**，因此不纳入版本控制。每台机器各存一份，`git pull` 不会覆盖。

WiFi credentials, the host IP, and toolchain paths differ per machine, so they are not version controlled. Each machine keeps its own copy and `git pull` never overwrites it.

### 1. 配置文件位置 | Where the files live

| 文件 / File | 内容 / Contents | 是否入库 / Tracked |
|---|---|---|
| `code/app_config.example.h` | 默认值模板 / Default template | 是 / Yes |
| `code/app_config.h` | WiFi 与 IP 实际值 / Real WiFi and IP values | 否 / No |
| `local_config.bat` | 工具链路径覆盖 / Toolchain path override | 否 / No |

这三个文件都已在 `.gitignore` 中排除实际配置，只保留模板。

The two real config files are gitignored; only the template is tracked.

### 2. 首次使用 | First-time setup

不需要手动创建。`build_headless.bat` 和 `flash.bat` 在启动时会检查 `code/app_config.h`，不存在就从模板复制一份：

You do not need to create it by hand. Both scripts seed `code/app_config.h` from the template when it is missing:

```bat
if not exist "code\app_config.h" copy /Y "code\app_config.example.h" "code\app_config.h"
```

已存在的文件**不会**被覆盖，因此本机改过的值不会被脚本冲掉。

An existing copy is never overwritten, so your local values survive.

### 3. 设置 WiFi 与上位机 IP | Setting WiFi and the host IP

打开 `code/app_config.h`，修改四项：

Open `code/app_config.h` and edit:

```c
#define APP_WIFI_SSID           ("Mi9 Pro 5G")    /* 板子要连的热点名 */
#define APP_WIFI_PASSWORD       ("20070510")      /* 热点密码 */
#define APP_TARGET_IP           ("192.168.100.8") /* 运行逐飞助手的电脑 IP */
#define APP_TARGET_PORT         ("9086")          /* 助手监听的 TCP 端口 */
#define APP_LOCAL_PORT          ("6666")          /* 模块本地端口 */
```

`APP_TARGET_IP` 填的是**跑逐飞助手的那台电脑**的地址，不是开发板。查法：

`APP_TARGET_IP` is the address of the **PC running the assistant**, not the board. Find it with:

```bat
ipconfig
```

取与开发板同一网段的那块网卡地址。例如电脑通过热点连着手机、地址是 `192.168.235.8`，就填这个值。改完必须重新编译烧录，因为它是编译期常量。

Pick the adapter on the same subnet as the board. It is a compile-time constant, so re-flash after changing it.

### 4. 工具链路径 | Toolchain path

`flash.bat` 和 `build_headless.bat` 按以下顺序查找 AURIX Studio，命中即用：

Both scripts resolve AURIX Studio in this order:

```text
1. local_config.bat 里的 FLASHER        （最高优先级 / highest priority）
2. 环境变量 AURIX_STUDIO
3. C:\Infineon\AURIX-Studio-1.10.10
4. D:\Infineon\AURIX-Studio-1.10.10
```

装在别的盘或别的版本时，在仓库根目录新建 `local_config.bat`（不入库）：

If Studio is installed elsewhere, create `local_config.bat` in the repo root (untracked):

```bat
set "FLASHER=D:\Infineon\AURIX-Studio-1.10.10\tools\AurixFlasherSoftwareTool_v3.0.4\AURIXFlasher.exe"
```

如果只是换了安装盘，通常不用这一步——第 3、4 条已经覆盖 C: 和 D: 两种常见情况。

Changing the install drive alone usually needs no override; steps 3 and 4 already cover C: and D:.

### 5. 检查当前生效的配置 | Checking what is in effect

```bat
git check-ignore -v code/app_config.h    确认它被忽略 / confirm it is ignored
type code\app_config.h                   查看本机实际值 / show local values
git status --short                       不应出现 app_config.h / must not list it
```

`git status` 里出现 `code/app_config.h` 或 `local_config.bat` 说明 `.gitignore` 规则被改坏了，检查后再提交。

If either file shows up in `git status`, the ignore rules are broken — fix them before committing.

## 基本测试 | Basic Tests

### 1. 上电安全检查 | Power-on Safety Check

确认上电后电机不应自行转动，PWM 初始输出应为零或处于安全状态。

The motors must remain stopped after power-on, and the initial PWM output must be zero or otherwise safe.

### 2. 电机开环检查 | Open-loop Motor Check

依次进行单轮、双轮、正转、反转和停止测试：

Test one wheel, both wheels, forward, reverse, and stop in sequence:

```text
只测试左轮
只测试右轮
两轮同时正转
两轮同时反转
发送停止命令并观察是否保持停止
```

正常现象是轮子对应关系正确、方向符合命令，停止后不会自动重新启动。

The expected result is correct wheel selection and direction, with no automatic restart after a stop command.

### 3. 编码器检查 | Encoder Check

低速转动轮子，检查编码器计数是否变化，并确认电机正方向对应正确的反馈符号。

Rotate the wheels slowly and verify that the encoder counts change and that the feedback sign matches the motor direction convention.

### 4. PID 速度检查 | PID Speed Check

逐步增加目标速度，观察实际速度是否跟随目标变化。正常现象包括：

Increase the target speed gradually and observe whether the measured speed follows it. Expected behavior includes:

```text
启动平稳
目标速度提高后实际转速提高
稳态时不会持续加速
左右轮方向一致
目标清零后电机停止
```

The controller should start smoothly, track speed changes, avoid continuous acceleration at steady state, keep both wheel directions consistent, and stop when the target is cleared.

### 5. 摄像头图像与图像算法流水线 | Camera Image and Vision Pipeline

固件用于调试摄像头与图像算法，不驱动电机。上电后连接 WiFi，通过 TCP 把画面发给逐飞助手（SeekFree Assistant）显示；屏幕只显示调试状态，不显示图像。

The firmware is for camera and vision debugging and does not drive the motors. After power-up it joins WiFi and streams frames to SeekFree Assistant over TCP; the TFT only shows debug status.

每帧处理顺序：

```text
mt9v03x_image --memcpy--> vision_gray
              --vision_otsu_threshold_default()--> 阈值
              --vision_binarize()--> vision_bin（0/1）
              --vision_open_3x3()--> 去噪
              --0/1 放大为 0/255--> image_copy --> 上传
```

```text
KEY2  立即停止两轮（安全兜底）
TFT   显示 WiFi / IP / CAM 状态、IMG: streaming，以及每秒刷新的 THR 与 FPS
```

算法本体在 `tools/vision_lab/vision/vision.c`，修改后执行 `python tools/vision_lab/sync_to_firmware.py` 单向同步到 `code/`。`code/` 下的副本不要手改。

The algorithms live in `tools/vision_lab/vision/vision.c`. After editing, run `python tools/vision_lab/sync_to_firmware.py` to copy them into `code/`; do not hand-edit the copies there.

预期现象：

| 场景 | 预期 |
|---|---|
| 正常出图 | 上位机显示去噪后的二值图，黑白分明、边线连续，孤立噪点被开运算清除 |
| 遮挡镜头 / 强光 | 二值图趋近单一颜色，阈值随之明显变化 |
| 一直 `CAM FAIL` | 摄像头未接、供电不足或排线松动 |

Expected behavior:

| Scene | Expectation |
|---|---|
| Normal capture | Assistant shows a denoised binary frame with clean edges; isolated noise is removed by the opening |
| Lens covered or bright light | The binary frame tends to a single color and the threshold shifts accordingly |
| Persistent `CAM FAIL` | Camera not connected, insufficient power, or a loose cable |

已知约束：

1. 开运算会腐蚀最外一圈，最底一行常常全黑，扫描行不要取 `h-1`。
2. 画面完全均匀时 Otsu 返回 0，因为没有任何阈值能同时得到两个非空类。
3. 单一全局阈值无法处理透视造成的不均匀光照，后续需要分区阈值或限定 ROI。
4. `vision_bin` 存的是 0/1，直接上传会全黑，必须放大成 0/255。

Known constraints:

1. The opening erodes the outermost ring, so the bottom row is often all black; do not scan row `h-1`.
2. A perfectly uniform frame yields 0, because no threshold produces two non-empty classes.
3. A single global threshold cannot handle illumination gradients caused by perspective; region-wise thresholds or a restricted ROI are needed later.
4. `vision_bin` holds 0/1 values; uploading it as-is looks all black, so scale it to 0/255.

## 软件架构 | Software Architecture

项目采用分层和接口化设计：

The project uses a layered design with explicit interfaces:

```text
应用层 app.c
    ↓ 运动命令和运行模式
控制层 speed.c / pid.c
    ↓ 控制输出
设备层 motor.c / encoder / key.c
    ↓
TC264 外设和硬件
```

`app.c` 负责应用状态和运动命令；`speed.c` 负责读取反馈并运行左右轮速度控制；`pid.c` 提供通用 PID 算法；`motor.c` 负责将控制量转换为驱动器输出；中断统一放在 `user/isr.c`。

`chassis.c` 提供线速度/角速度、左右轮目标速度和转向角接口，当前使用抽象定点速度单位；`servo.c` 提供 50 Hz PWM 和渐变输出。底盘测试应用通过底盘接口统一控制驱动轮和舵机。

底盘模块同时管理整车转向限幅：转向角范围为 40° 到 140°，中位为 90°；`servo.c` 只负责通用舵机 PWM 和渐变输出。应用层应通过 `chassis_set_steering_angle()` 设置转向角，不应直接绕过底盘限幅调用舵机接口。

`app.c` manages application states and motion commands. `speed.c` reads feedback and runs the two wheel speed controllers. `pid.c` provides the reusable PID algorithm. `motor.c` converts control output into driver signals, while interrupt handlers are kept in `user/isr.c`.

`chassis.c` provides linear/angular velocity, wheel-speed, and steering-angle commands using abstract fixed-point units. `servo.c` provides 50 Hz PWM and ramp output. The chassis test application uses the chassis interface for both drive wheels and steering.

The chassis module also owns the vehicle steering limits: 40° to 140° with 90° as neutral. `servo.c` only provides generic servo PWM and ramp output. Application code should use `chassis_set_steering_angle()` so the chassis limit cannot be bypassed.
当前 PID 参数为：

The current PID parameters are:

```text
KP = 1000
KI = 40
KD = 0
输出范围 = -5000 到 5000
控制周期 = 10 ms
```

这些参数只适用于当前硬件和测试条件。更换电机、负载、供电或编码器后，需要重新验证和整定。

These values are specific to the current hardware and test conditions. Retune and verify the controller after changing the motors, load, power supply, or encoders.

## 协作与提交 | Collaboration and Commits

建议每个功能先在独立分支完成，再合并到 `main`。一次提交尽量只解决一个问题，并在提交说明中写清楚修改内容和验证方式。

Use a separate branch for each feature and merge it into `main` after review. Keep each commit focused on one change and describe both the modification and the verification method.

常用命令：

Common commands:

```bash
git status
git switch -c feature/your-feature
git diff
git add code user build_headless.bat flash.bat
git commit -m "feat: describe the change"
git push -u origin feature/your-feature
```

不要提交编译生成物、临时日志或个人工具配置。提交前检查 `git diff`，确认没有把无关文件加入暂存区。

Do not commit build artifacts, temporary logs, or personal tool configuration. Review `git diff` before committing and make sure unrelated files are not staged.
