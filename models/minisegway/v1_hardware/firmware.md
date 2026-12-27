# G474 Build & Run 固件

本轮接通真实HAL组合与受限维护入口。原C99控制/安全、TIM6 2ms、ReferenceBlock640B保持。默认`CALIBRATION_ACCEPTED=0 / LQR_QUALIFIED=0 / BENCH_QUALIFIED=0`，正常及维护电机输出均禁止。没有实物烧录、转矩标定或平衡验收。

## 实际配置

`board_io.c`复用锁定的官方ST LSM6DSOX寄存器驱动及CubeG4 HAL：SPI2 mode3/5.3125MHz，833Hz XL/GY、±4g/±500dps，PC4 DRDY；TIM2/3正交计数3200/output rev；TIM1 CH1/2 20kHz；ADC1 PC0/1驱动CS、PC2母线。引脚见[pinout](pinout.md)。SPI饱和/错误、DRDY关联竞态、5ms freshness、计数跳变及2ms deadline检查保留。DRDY是寄存器ready，不是已校准MEMS采集时刻；真实延迟/WCET待测。

驱动实际改为Pololu4035/DRV8874修改版：PH/EN、PMODE本地GND、IMODE Hi-Z，R2/R4拆除、R3=2.49kΩ、REF3318独立VREF。官方[数据表§7.3.2–7.3.4](https://www.ti.com/lit/ds/symlink/drv8874.pdf)及[载板原理图](https://www.pololu.com/file/0J1862/drv887x-single-brushed-dc-motor-driver-carrier-schematic.pdf)是适配依据。借用官方PH/EN及IPROPI；适配既有HAL；拒绝G2旧offset/gain、直接Nm→PWM和把正常chop当故障。详细保护/改板见[电气配置](hardware_parameters.json)。

`cb_voltage_model`保持既有Nm→模型电流→R/Ke电压→bus归一化的语义；R/Kt/Ke是待测估计。生成器选用已冻结`campaign_r1_correction/hardware_control_r1.json`的硬件K及I0命令补偿0，没有重新综合。原baseline K/Q/R/C99不改。DRV8874软件电流目标1.1A是驱动适配，原离线实验的1.375A条件未被改写，也不据此宣称新执行链通过。

CS标度offset0、1.1205V/A，诊断采样允许PH/EN drive或brake的稳定PWM区间，避开边沿/wrap；内部chopping不同步且镜像误差未实测，因此电流仍是条件瞬时幅值，不是准确转矩。无采样覆盖/SLP低/ADC轨顶为NaN；>1.4A诊断或nFAULT低锁故障。温度没有数值传感器，热保护通过合并nFAULT上报，不能区分UVLO/OCP/TSD。母线11.8..15.2V gate不替代硬件过压保护。

睡眠唤醒与方向反转先保持PWM零，再留一个2ms control period后输出；数据表tWAKE=1ms为典型值，真实3.3V唤醒波形仍需测量。驱动未就绪/急停/异常时清PWM及nSLEEP请求；硬件AND/下拉和物理急停是独立输出边界。`actual_nm`始终NaN，电气命令已接受不等于实际转矩已测量。

## 构建、身份和烧录

```bash
cd ~/projects/CompanionBot
source scripts/env.sh
.venv/bin/python -c 'import sys; print(sys.executable,sys.version)'
.venv/bin/python -m pip --version
# 首次缺少锁定依赖时执行，无需改用系统Python
.venv/bin/python tools/embedded/fetch_upstream.py
.venv/bin/python tools/embedded/fetch_imu.py
bash scripts/build_firmware.sh models/minisegway/v1_hardware/build_run/firmware/arm_build
bash scripts/flash_firmware.sh --build-dir models/minisegway/v1_hardware/build_run/firmware/arm_build
# 用户断开电机主电源并接好ST-LINK后，才执行实际烧录/readback verify
bash scripts/flash_firmware.sh --build-dir models/minisegway/v1_hardware/build_run/firmware/arm_build --execute
```

ARM工具链默认`.venv/embedded/native/usr`，可设`COMPANIONBOT_ARM_GCC_ROOT=/usr`使用发行版安装的ARM GNU工具链（例如Pi ARM64主机）；底层对应CMake `ARM_GCC_ROOT`；CMake原生生成ELF/BIN/HEX/map。脚本检查锁定上游、冻结配置、canonical header及板工程，再生成`release_manifest.json`：实际header SHA、固件identity、产物SHA、compiler/上游来源和三项资格。OpenOCD复用官方`program ... verify reset exit`命令，默认只打印，未在本机调用真实设备。

启动UART持续50Hz STATUS128+SENSOR129。只读请求8/回复132提供与ELF内`cb_firmware_identity`相同的ASCII版本/driver/headerSHA；原session仅识别设备boot，不代替版本。停止bridge后可直接核验：

```bash
.venv/bin/python tools/embedded/firmware_identity.py --device /dev/companionbot/mcu \
  --manifest models/minisegway/v1_hardware/build_run/firmware/arm_build/release_manifest.json
```

SWD也可用同ELF执行`x/s &cb_firmware_identity`。不能把只有“build成功”当烧录或实体身份匹配。

## 标定和受保护台架入口

```bash
.venv/bin/python tools/embedded/configure_hardware.py --template \
  --output models/minisegway/v1_hardware/build_run/measured_input.json
# 测量后填写同一configuration_id、全部values、资格bool和对应真实证据路径
.venv/bin/python tools/embedded/configure_hardware.py \
  --input models/minisegway/v1_hardware/build_run/measured_input.json \
  --output models/minisegway/v1_hardware/build_run/measured_calibration.h
bash scripts/build_firmware.sh models/minisegway/v1_hardware/build_run/firmware/measured_build \
  "$PWD/models/minisegway/v1_hardware/build_run/measured_calibration.h"
```

生成器拒绝错configuration、NaN/缺字段、非法符号和提高电流上限；不得修改宏规避。`bench_qualified`需要`bench_evidence`，记录实际保护改板、VREF/硬限流、急停/下拉、空载支架和线束检查；不要求先给LQR资格。`calibration_accepted`/`sensor_evidence`独立管理轴向/偏置/编码器校准；`lqr_qualified`/`controller_evidence`仍需要Owner审核实体条件，仅允许本轮冻结硬件K。工具只能核对证据文件存在，不能判断真实性；host fixture不能签发实体资格。

**正常boot不接受维护7。** PC9加3.3V维护跳线后复位，固件永久选择该次boot维护分支，拒绝所有正常Reference/heartbeat/yaw/resume；退出须停机拔跳线再复位。PC9有本地下拉，PC13仍为原physical arm，PC8急停及驱动nFAULT必须健康。工具独占串口，不经过Agent/Nav2：

```bash
# 停止正式app/bridge；车体固定在保护支架，双轮离地，先释放arm按钮
.venv/bin/python -m pip install -r firmware/requirements-commissioning.txt
.venv/bin/python tools/embedded/motor_bench.py --device /dev/companionbot/mcu \
  --side left --duty 0.05 --duration-ms 500 --fixture-secured \
  --output models/minisegway/v1_hardware/build_run/bench_left_01.json
```

收到pending后5s内重新按住physical arm才开始；单轮|duty|≤10%、持续≤1s，不用Nm冒充已标定输出。按钮释放、PC9/急停/传感器/驱动失效、STOP、超时或deadline故障立即取消；旧sequence不能恢复。丢失Pi通信时MCU本地≤1s截止仍生效。默认未bench-qualified会明确拒绝，不能通过软件夹具解除。需用示波器/电流探头看实际保护行为；工具completed只说明MCU完成了受限命令。

原始IMU和有符号TIM计数换算角/速率在未calibration时仍输出诊断；129 valid bit0/1仍为false，raw bit7/8区分可读数与资格。它们可供首次手动方向检查，不进入SpatialState运动许可。首次平衡与失败恢复见[commissioning](commissioning.md)。

## 验证边界

host测试实际链接app/board_io和官方IMU C驱动，HAL/时钟/执行器是显式fixture，覆盖默认输出禁止、raw诊断、维护边沿/限幅/期限/故障/replay和原C99 HARD_STOP；虚拟cycles不能证明MCU性能。构建和原始日志在`build_run/firmware/`。没有IMU/编码器/driver/实车时所有物理资格保持false；CubeMX/Keil GUI再生成和实体WCET仍未验收。
