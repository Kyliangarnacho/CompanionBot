# 最终Lite软件配置

实际参数正本为`../cost_revision/hardware_parameters.json`，独立一次LiteK为`../cost_revision/control.json`。驱动为12pin/R150波特律动DRV8833，IMU为GY-521 MPU6050，电机为低电流JGA25-371；不是原Pololu/LSM6DSOX配置。已匹配适配、A/B固件、构建/烧录和标定命令见[固件说明](../cost_revision/firmware/README.md)。

`pi_profile.json`只要求真实Pi5和G474/VCP，默认motion_enabled=false、publish_device_spatial=false、task_navigation_enabled=false；`hardware_match.json`说明已实现的规格/软件匹配，不能当实际供应商或实体资格。到货后的sensor/geometry/actuator证据仍需原验证，缺任一项禁止输出。正式入口仍只有`scripts/demo_stage8_interaction.py`。

MPU6050的DRDY是寄存器就绪，不是曝光；2ms名义滤波延迟由估计器age显式处理。没有以伪造更小不确定性满足Full空间门槛。Lite有限body运动消费真实MCU控制horizon及原clock映射，不依赖虚假的TF/导航健康；没有定位就不发map→odom。Full默认空间合同与主控制周期保持。

A按`../Build_and_First_Boot.md`部署。首次前进/左转文件分别0.03m/s和0.12rad/s、2s；原MotionAuthority→TwoPathProducer→UART→Safety路径复用。移除/变更文件、期限或退出STOP，不另开第二实例抢串口。B明确独立编译local-buttons，PB0/PB1的真实本地源复用同Safety；UART不能运动接管，B不是Pi失联隐藏fallback。

A/B软件构建和边界检查不等于实体运动通过；无电流镜/实际Nm反馈保持unknown。进程关闭只报告CLOSED和末次真实MCU状态，不推断物理DISARM。实物前所有sensor/controller/bench资格默认false，需按手册逐步采集和接受，首次controller许可不是先前已经成功平衡的证明。
