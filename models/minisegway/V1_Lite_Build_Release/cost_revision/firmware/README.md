# 已匹配Lite器件的G474固件

这两份固件使用同一G474 HAL、估计器、LQR、Yaw PD、allocator、wire v2和MCU Safety。实际参数正本为`../hardware_parameters.json`，一次生成的Lite控制参数为`../control.json`；原Full默认header与冻结仿真参数不变。发布产物默认`CALIBRATION_ACCEPTED=0/LQR_QUALIFIED=0/BENCH_QUALIFIED=0`，上电DISARMED；这不是器件适配缺失，而是需要到货后的方向、保护及受保护首次试车记录。`HARDWARE_VERIFIED=false`。

| 方案 | header / 产物目录 | 正式指令源 |
|---|---|---|
| 推荐A | `lite_A.h` / `../results/firmware_A/` | 原Pi MotionAuthority→TwoPathProducer→UART；本地按键源关闭 |
| 备用B | `lite_B.h` / `../results/firmware_B/` | 明确编译选择的本地PB0/PB1按键；UART只读诊断及Safety STOP，拒绝运动/heartbeat/resume接管 |

两者均有ELF/BIN/HEX/map、独立`calibration.h`、许可证与SHA manifest，identity分别含`operator=uart`或`operator=local-buttons`。B不是Pi失联时的隐藏fallback；接回Pi时烧录A，不改C99核心。

## 复现和烧录

在仓库根目录，先确认`.venv/bin/python`、Python3.12及同解释器的pip归属。以下命令不安装服务、不arm；最后烧录命令默认只核SHA和显示OpenOCD命令，不接触ST-LINK。

```bash
export LITE=models/minisegway/V1_Lite_Build_Release/cost_revision
.venv/bin/python tools/embedded/configure_hardware.py --parameters "$LITE/hardware_parameters.json" --control "$LITE/control.json" --output "$LITE/firmware/lite_A.h"
bash scripts/build_firmware.sh "$LITE/results/firmware_A" "$LITE/firmware/lite_A.h"
bash scripts/flash_firmware.sh --build-dir "$LITE/results/firmware_A"
# 备用B，只增加明确的编译选择：
.venv/bin/python tools/embedded/configure_hardware.py --parameters "$LITE/hardware_parameters.json" --control "$LITE/control.json" --local-operator --output "$LITE/firmware/lite_B.h"
bash scripts/build_firmware.sh "$LITE/results/firmware_B" "$LITE/firmware/lite_B.h"
```

用户检查目标G474、供电跳帽、电机断电后，亲自给相应烧录命令增加`--execute`，必须verify/readback成功。A由Pi枚举ST-LINK/VCP供电；B按电气图使用E5V/JP5[5-6]独立供电，不能误以为无USB host的普通充电线会令JP5[1-2]运行。实际接线和跳帽以机械/电气包为准。

## 到货后的独立标定文件

`measured_A.template.json`和`measured_B.template.json`是原生成工具产出的完整模板，字段不能删减或混用模式。模板均未接受任何实物资格。将它复制到新的调试会话目录，录入实际整圈计数、轮径、极性、ADC比例和陀螺零偏等；保持未知项和未完成资格明确，不用软件容差掩盖接线错误。B的configuration_id有`-local-buttons`后缀，A文件不能当B标定。

```bash
# 使用新会话目录，保留原始失败数据；以下input为用户实际填写的文件。
.venv/bin/python tools/embedded/configure_hardware.py --parameters "$LITE/hardware_parameters.json" --control "$LITE/control.json" --input path/to/measured_A.json --output path/to/commissioning_A.h
bash scripts/build_firmware.sh path/to/new_build path/to/commissioning_A.h
# B的同样命令额外加 --local-operator。
```

sensor资格需要真实IMU/编码器数据；bench资格需要真实接线、独立失能与低风险保护检查。controller证据在首次平衡前可以是Owner对已保存名义K、方向与保护检查的**受保护试车许可**，不是声称已经平衡成功。实物初调后记录实际结果，不能用许可文件将`HARDWARE_VERIFIED`改true。任何资格仍需原physical arm新边沿；缺证据文件、超选定电流目标、错configuration_id或另换gain会被生成工具拒绝。

## 板级实际合同

- MPU6050：I2C1 PB8/PB9，PC4 DRDY，0x68，1kHz、±4g、±500dps、DLPF1。burst14字节按big-endian转换SI。`sample_us`仍是DRDY寄存器就绪时间；估计age显式加2ms名义滤波延迟，不声称曝光时刻或Full空间时间资格已通过。
- DRV8833：PA8/9/10为TIM1 CH1/2/3 AF6，**PA11为CH4 AF11**；四路20kHz、两向对称drive/coast；PB10共用nSLEEP，PC6单nFAULT。反向前清同桥两CCR，不引入100ms换向停顿。外部失能门和下拉仍独立于软件。
- 2S边界：电池6.4..8.6V、平均电机电压≤8.4V、软件模型电流目标0.3A、每轮allocator上限由Lite control给定。该软件模型不是电流闭环或真实转矩反馈。模块无电流镜，电流和actualNm保持NaN/无效。
- Lite A/B均把PB0/PB1设为输入下拉，A不读取按钮；B接回Pi并刷A时可保留按键线，不会把接3.3V的按键变成推挽低输出。旧Full的PH输出保持。G474 reset、传感/驱动/电源故障及deadline错误原硬门保持。PC9维护boot与正常控制互斥，现有受限单轮测试仍≤10%duty、≤1s并须本地按住arm。

`companionbot_g474_lite.ioc`是新增可审阅的Lite引脚/时钟项目说明，原`.ioc`仍为Full。实际构建使用已交付HAL C与独立header；未执行CubeMX/MDK GUI，也未验证GUI重生成。

## B的实际操作

通过支架、极性、资格与正常boot检查后，保持两个运动键释放，新按PC13本地arm进入静止平衡。PB0新按并保持请求最多2s的平滑低速前进（≤0.03m/s），PB1请求最多2s左转（≤0.12rad/s）；松键、同时按两键或到期调用原Safety STOP。前进块可能有约50–100ms排队，但许可deadline从按键起计，不额外延长。**STOP完成有原制动过程，不等于2s时物理轮速瞬间为零。** 持续按住不会重触发，刹车期间新按不排队；原Hard故障/外部Safety STOP不会被本地源自动解除。物理急停失能会倾倒，保护架接住车体。

本轮host检查和ARM构建是软件证据；没有实际供电、烧录、波形、温升或平衡记录。最终检查与保留失败见`../results/firmware_validation.json`。
