# V1 hardware RC：有限验证范围

开工范围（2026-10-28，无实体）：先固定一套BOM，最多比较3种电机/驱动，禁止以反复换型或增益搜索制造成功。

1. 官方尺寸、孔位、电气、编码器计数、轴连接、供电/反灌与价格逐项登记。预算只证明明确假设，不认证实物额定连续转矩。
2. G474 ARM Release实际交叉构建、Flash/RAM；正式board_io经HAL测试替身验证IMU字节/单位、encoder wrap、故障、PWM/ADC和输出禁止，替身不是设备。
3. C99/firmware CTest、Python现有完整测试、ROS包构建/CTest；UART PTY完整协议与CRC/断流/重连回归。
4. 原native五套199300 tick，原SLAM 82s、原Nav2/正式Agent有限回归各一次；非确定性失败保留，不反复运行取绿。
5. 派生硬件MuJoCo仅三个固定初始pitch（0/2/5deg）×空载/1kg，2s每例，1ms physics/2ms control。只用原K、原轮端限幅及显式理想轮端执行，记录跌倒/饱和；不调gain、不称硬件闭环认证。若详细质量/惯量不齐，使用清楚标明的预算模型并列阻断。
6. 部署脚本语法、设备缺失/错误profile/未标定fail closed、时钟边界与设备metadata软件夹具。x86不能认证Pi5 ARM64原生性能/USB/温升。

DESIGN_READY须所有关键采购/装配/保护参数有证据且无阻断；SOFTWARE_READY须实际设备闭环接口完整且通过无实体可做的验证。HARDWARE_VERIFIED固定false。任一失败不修改冻结truth/tolerance/模型/控制参数，保留原始结果。

## 有限计划修正：惯量坐标错误

收口审查发现第一批脚本把ROS[x前,y左,z上]惯量直接传给模型[X轮轴,-Y前,Z上]，漏交换Ixx/Iyy。旧六例全部保留但不能当精确硬件结论。修正脚本并用最终canonical布局仅再运行原0/2/5deg×0/1kg的6例2s，无增益/限幅/周期改动、不继续搜索；这是修复已证建模错误，非反复取绿。输出独立`results/dynamics_corrected_axes/`并完整复制本次参数，最终动态结论以这批修正模型为准。
