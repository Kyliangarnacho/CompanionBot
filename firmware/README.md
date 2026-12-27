# CompanionBot STM32 C/HAL

NUCLEO-G474RE ARM GNU工程复用原C99控制/安全核，无ROS/RTOS。USART2 DMA、TIM6 500Hz、官方LSM6DSOX/SPI、TIM encoder和DRV8874 PH/EN/IPROPI/nFAULT/nSLEEP已实现；原640B ReferenceBlock及控制算法保持。默认sensor/controller/bench三项资格均false，物理输出禁止，actual Nm未知保持NaN。

根目录运行`bash scripts/build_firmware.sh <build目录> [实测header绝对路径]`生成ELF/HEX/BIN/map及含SHA身份的release manifest。`bash scripts/flash_firmware.sh --build-dir <build目录>`只打印核验后的ST-LINK/OpenOCD命令，用户加入`--execute`才实际烧录。未在本工程操作真实硬件或GUI。

[固件/标定/独立受限维护入口](../models/minisegway/v1_hardware/firmware.md)、[wire扩展](../models/minisegway/v1_hardware/wire_extension.md)、[pinout](../models/minisegway/v1_hardware/pinout.md)、[首次调试](../models/minisegway/v1_hardware/commissioning.md)、[上游与许可证](UPSTREAM.md)。`COLCON_IGNORE`只将固件排除于ROS包发现，不另建正式Demo或运动权限系统。
