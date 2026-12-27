# DRV8874与供电接线合同 — build/run r1（HOLD）

选定 **Pololu4035 DRV8874PWPR**，不再沿用G2#2992标度。已有`board_io`引脚保持；本轮固件profile和canonical驱动参数选择4035，实际输出仍由未通过的校准/硬件资格和本地physical arm禁止。`power_safety.sch`/cache.lib为可编辑连接级KiCad legacy原理图，`power_safety.net`/`connection_design.json`/`net_connections.csv`为同一连接事实的导出。75元件/71网已做往返检查；没有KiCad GUI/ERC或实物确认，不是可下单PCB。

每轮板端改装（按[Pololu实际0J1862原理图](https://www.pololu.com/file/0J1862/drv887x-single-brushed-dc-motor-driver-carrier-schematic.pdf)）：拆R2(10k SLEEP→VREF)、拆R4(20k IMODE→GND)；R3换2.49kΩ0.1%，PMODE在板端焊GND，IMODE留板端高阻不拉线。REF3318AIDBZR脚1=3.3VIN/2=1.8VOUT/3=GND；输入100nF、输出1µF；OUT经3.40k0.1%至VREF，VREF经10.0k0.1%至板端GND。每板独立参考，SLEEP板端1k下拉，EN/PH各10k下拉。

由[TI SLVSF66A](https://www.ti.com/lit/ds/symlink/drv8874.pdf)表6选择IMODE Hi-Z：固定off-time、短路OCP锁断、正常chop不拉nFAULT。PH/EN在nSLEEP上升时锁存PMODE=0；EN=0为低边制动，nSLEEP=0为高阻。3.3V逻辑受支持。不要把未改装的4035按此接上线。

VREF=1.34328358V；CS=1.1205V/A、offset=0。参考/分压预算±1%、R3±0.1%、1–2A镜像误差±6%时，静态trip1.11854..1.28939A；软件电流目标1.1A。该数字没有给出开关overshoot上界或电机热额定；blanking/deglitch/sense delay只有典型值，仍须限流假负载测试后再允许电机。ADC仅在有效drive窗口给出瞬时电流幅值，不能等价为带符号actualNm。固件按原R/Ke/Kt模型将Nm→目标电流→所需电压→有母线限制的duty；模型量必须标requested/estimated，actual torque保持unknown。

左右信号逐项见`mcu_driver_wiring.csv`：PA8/PA9 PWM20kHz，PB0/PB1 PH，PB10/PB11经SN74LVC2G08与独立急停返回相与到SLEEP，PC6/PC7 nFAULT(接收端10k上拉3.3V)，PC0/PC1 IPROPI，PC2母线100k/20k分压、1k ADC串联、100nF。MCU3.3V取NUCLEO3V3，不另接5V；编码器5V经过SN74LVC14AD四路转3.3V。FAULT开线无法用单根open-drain检测；温度只读IMU温度/DRV热关断，DRV没有可读连续结温，不能记录不存在的驱动温度数值。

PC9为新增维护启动跳线输入，接收端10k下拉；只在断电、轮离地、急停打开时插跳线到3.3V。已从ST官方UM2505 Rev7备用URL[dm00556337.pdf表16](https://www.st.com/resource/en/user_manual/dm00556337.pdf)核对PC9=CN10-1，3.3V=CN7-16，GND=CN10-9。B1由VDD按钮与100k下拉产生pressed=HIGH，SB16 ON/SB21 OFF；JP8设2-3取VDD作ADC参考或实测后配置，不能假设默认3.25V参考等于3.3V。维护模式与Agent/reference互斥，仍要求原PC13本地physical arm；一次仅单轮有界输出，超时/释放/故障立即禁能。

## 电池、保护与接线顺序

Bioenno BLF1206A原厂12V6Ah LiFePO4带PCM/BMS，满电14.6V；原厂匹配充电器、拆车离线充电。BAT+100mm内15A保险→BlueSea6006总开关→分配；电机7.5A支路经急停/手动复位自保持继电器NO触点→两个driver VIN。每板VM(反接MOS后)与GND就近2200µF35V/100nF及原3778泄放，**因泄放SOA未闭合，此连接不能上电放行**。不得在两个反接保护后VM之间加短路线“共享电容”。16AWG独立电池/电机回路回STAR_GND，24AWG信号独立回地，双绞电机线远离IMU/编码器，USB屏蔽不承担电机回流。

NC1断继电器线圈链、NC2清硬件AND interlock/PC8；解除蘑菇开关不会自动复位继电器，也不会代替本地physical arm。MCU复位/3.3V失电时依赖接收端下拉禁SLEEP；3.3V缓慢掉电/BOR、信号地断开/反灌与继电器DC开断/释放延迟需要假负载波形检查。急停切掉平衡转矩，必须机械接住。

逻辑支路7.5A保险→MeanWell SD50A5。**既有TPS259470L具体Pi保护电路已拒绝放行**：正常5.09V峰值大于最低5.04368V OVP，5A最坏路径Pi仅4.78V。仍保留原理图为审查证据，不得为了开机放宽OV阈值。Pi电源必须在假负载实证启动/欠压/过压/反灌后再接板；GPIO5V与USB-C不得并联。USB/D435/A1/Nucleo加风扇预算1.8A超过Pi共享1.6A，缺合格分供电/防反灌方案，禁止仅提高配置限流参数来放行。

`release_status.json`列出的5V窗口、再生制动SOA、限流动态/温升、USB预算及实际端子面仍是具体采购阻断。先用DMM对`net_connections.csv`逐端通断/反接/地隔离检查，保持电机线拔出，再做限流假负载；现在没有真实上电、限流波形、热、转矩标定或实物急停证据。
