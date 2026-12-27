# V1 G474 候选固件与验证边界

实现接续原C99 receiver/safety/estimator/LQR/yaw/allocator、原TIM6 500Hz及USART2 UART DMA。新增真实LSM6DSOX SPI、TIM encoder、G2 PWM/DIR/SLP、ADC与本地故障输入，**发布候选默认`CALIBRATION_ACCEPTED=0`、`LQR_QUALIFIED=0`，实体输出禁用**。原冻结C99数值参数与640B ReferenceBlock不改；硬件参数来自`hardware_parameters.json`，通过生成header显式适配。

## 上游与复用

`firmware/upstream.lock.json`继续锁CubeG4 v1.6.1及HAL/CMSIS实际提交。新增`firmware/imu.upstream.lock.json`锁[ST LSM6DSOX PID driver](https://github.com/STMicroelectronics/lsm6dsox-pid/tree/2e86793125f7f46b6195fce93a2b3cb76a51e564)，BSD-3-Clause；WHO_AM_I、BDU、量程、ODR和INT路由复用其实际register API，HAL回调仅提供SPI事务。源码下载到`.venv/embedded/upstream/`，不vendor第三方源。

官方HAL、startup、linker及UART ReceptionToIdle样例的来源/许可证见`firmware/UPSTREAM.md`。Borrow官方外设实现和固定容量核心；Adapt板级资源/显式标定；Reject普通差速PID、在ROS调500Hz控制、假sensor_valid和Nm直接线性映射PWM。

## 真实I/O实现

- LSM6DSOX：SPI2 mode3名义5.3125MHz、WHO_AM_I0x6C、reset轮询有界20ms、BDU/自增、±4g、±500dps、XL/GY833Hz。PC4 XL DRDY IRQ记录扩展DWT时间，主循环低于control优先级读取STATUS和12B burst。两路ready不足延后，SPI错误/饱和拒绝，DRDY在burst期间改变则拒绝关联。500Hz消费者只接纳新序号且age≤5ms，不重复当新读数。
- LSM6DSOX该SPI寄存器接口没有本工程可用的帧CRC，HAL SPI CRC关闭；UART外层仍为原CRC32。WHO_AM_I、HAL错误、ready/age与饱和检查不能保证发现任意SPI静默bit-flip，需接线/噪声实测，不能声称已获得CRC传感器完整性。
- source语义是**XL寄存器ready edge**，不是MEMS真实采样瞬间；gyro相位、数字滤波群延迟和IRQ入口延迟未认证。配置相同ODR不能证明六轴硬同步，至少1/833≈1.201ms相位预算之外还需实测。桥时钟mapping不能消除传感器延迟。
- TIM2/3：TI12、ARR65535、signed modular delta累计int64。每次增量>|200|、无正采样间隔或>10ms拒绝并锁板级encoder故障。64 counts/motor-rev已含x4，50:1输出3200，不能再乘4。左右符号经测量header输入共享estimator。
- 电池ADC：PC2分压名义100k/20k+100nF，ADC12bit、长采样，参考电压/分压比例可标定；低于11.8V或高于15.2V阻止驱动。滤波RC约1.67ms只用于慢母线诊断，不代替硬件过压保护。
- 驱动CS：PC0/1，只在PWM高电平中部读取；检查转换前后timer相位、过边沿或wrap拒绝；50mV offset、40mV/A得到驱动窗电流**幅值**。低duty、刹车、SLP低时NaN；未知不填零。ADC参考、offset/gain、边沿settling均待实测，3A诊断触发不是独立过流保护。

## 轮端转矩到执行

`cb_voltage_model`输入轮端requested Nm、规范wheel-body rad/s、实测bus V及候选R/Kt/Ke/I0，先计算电流模型、Coulomb摩擦近似，再`V=I*R+Ke*omega`、限制平均电压≤12V，除以bus得到signed duty。`CURRENT_LIMIT_A`只是模型目标限幅，不是已测闭环电流保证。实际低端硬件chopping、齿轮效率/摩擦/反向死区/电感/热漂需台架辨识。

`cb_board_write_torques`返回1只表示电气寄存器输出已接受；actual Nm始终NaN、`actual_valid=false`。原STATUS的actual不复制allocator输出；新增129含duty、drive-window current与模型clip flags。全电流闭环、精确轮端力矩反馈均未实现。原LQR在派生模型失稳，未为得到通过改变gain。

## 安全与时序

所有启动PWM=0、SLP请求low。板级标定与controller资格、传感器/母线/驱动/急停正常只是必要条件；app还要求本地physical-arm新边沿、fresh heartbeat、NORMAL、近零参考/速度/姿态。Agent/ROS不能arm。断线、急停、时序错误及I/O故障禁用输出，部分锁存须重启；HARD_STOP/resume/epoch仍由原C99核唯一承担。

control release前后检查2ms期限，DWT分段最大值保留。HardFault/NMI/Error_Handler直接清PB10/PB11与TIM1 CCR后停机，不依赖HAL或正常主循环；IWDG继续作为独立复位后备。硬件AND门/下拉/急停是实际输出边界，未实物验证。

HSI/PLL名义170MHz、TIM6名义2ms，HSI实际频偏、UART误差与温漂须测量，不能用x86耗时认证MCU WCET。500Hz双精度运算的真实占用、SPI/ADC超时与IRQ屏蔽最坏情况尚未板上验收。

## 构建与标定

```bash
cd ~/projects/CompanionBot
source scripts/env.sh
.venv/bin/python -c 'import sys; print(sys.executable,sys.version)'
.venv/bin/python -m pip --version
.venv/bin/python tools/embedded/fetch_upstream.py --verify-only
.venv/bin/python tools/embedded/fetch_imu.py --verify-only
.venv/bin/python tools/embedded/configure_hardware.py --check-default
.venv/bin/python tools/embedded/export_frozen_config.py --check
.venv/bin/python tools/embedded/generate_board_projects.py --check
bash scripts/build_firmware.sh models/minisegway/v1_hardware/results/firmware/arm_build
cmake -S firmware/test -B models/minisegway/v1_hardware/results/firmware/host_build -DCMAKE_BUILD_TYPE=Release
cmake --build models/minisegway/v1_hardware/results/firmware/host_build -j4
ctest --test-dir models/minisegway/v1_hardware/results/firmware/host_build --output-on-failure
```

缺少上游时先用同venv执行`fetch_upstream.py`和`fetch_imu.py`，不得从任意浮动分支补源码。ARM发布产物、SHA及准确尺寸见`results/firmware/release/manifest.json`，host测试结果见`results/firmware/validation_summary.json`。host HAL是明确的软件夹具，ARM工程不链接它。

候选header由canonical JSON生成，`--check-default`检查一致；不得手工改宏放行。实测JSON必须提供同configuration_id、全部`values`、布尔资格及真实证据路径；每个正资格需要已有证据文件，controller资格另需4个有限辨识增益。生成工具不会arm/flash，也不能判断证据真实性，Owner须审核实测内容。

```bash
.venv/bin/python tools/embedded/configure_hardware.py --input /absolute/measured.json --output /absolute/measured_calibration.h
cmake -S firmware -B models/minisegway/v1_hardware/results/MEASURED_BUILD \
  -DCMAKE_TOOLCHAIN_FILE="$PWD/firmware/cmake/arm-none-eabi.cmake" \
  -DCB_HARDWARE_CALIBRATION_HEADER=/absolute/measured_calibration.h -DCMAKE_BUILD_TYPE=Release
cmake --build models/minisegway/v1_hardware/results/MEASURED_BUILD -j4
```

`values`字段名以`configure_hardware.py generate()`输出的CB_HW宏名去前缀为准；必须含左右encoder/motor signs、gyro biases、radius/CPR、nominal pitch、R/Kt/Ke/I0/current target limit，以及ADC_REFERENCE_V/BUS_DIVIDER_RATIO。缺项/NaN/非极性值/不合理电流或ADC参数拒绝。软件不能替实物签发资格，不能以host_fixture文件审批实体。

## 用户烧录与身份核对

本工程没有烧录或控制真实设备。默认未使能固件可由用户在电机主电源断开时用ST-LINK/CubeProgrammer烧录并readback verify，命令见commissioning.md。ELF保留只读`cb_firmware_identity`符号，字符串包含版本/wire/sensor schema和**实际所选标定header SHA256**。用户用同一个ELF启动GDB连接官方ST-LINK GDB server后，执行`x/s &cb_firmware_identity`；与release manifest相等才通过身份检查。地址以ELF符号表为准，不硬编码地址，不把UART session当固件身份。

## 未完成且不能跳过

没有已验收的本地受限电机空载测试模式；不建议发送运动参考来替代台架步骤。低端硬件限流、真正传感器source timing、轴向/极性/gyro标定、完整电机辨识与硬件LQR资格、DWT WCET、串口实体故障、急停/电源复位、ADC/热与真实actual feedback均未实体验收。固件可构建且有软件故障测试，不代表可直接使能实体。Keil与CubeMX再生成未人工操作验证；已交付的可复现构建路径是ARM GNU CMake。
