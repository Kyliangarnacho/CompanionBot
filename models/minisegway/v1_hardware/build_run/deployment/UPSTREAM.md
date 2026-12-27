# Deployment upstream decisions

- **Borrow** ROS 2 Jazzy官方[Ubuntu安装源](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/Installation/_Apt-Repositories.rst)：实际读取apt源配置步骤，采用官方ros2-apt-source Debian包和Ubuntu Noble/ARM64 apt，不手造另一个签名key/仓库配置。`deployment.py apt-source`只从该官方GitHub release下载匹配noble包，校验公开asset digest（若有），记录版本/URL/SHA；prepare脚本执行安装。不执行远程shell文本。
- **Adapt** systemd官方[service实现合同](https://www.freedesktop.org/software/systemd/man/latest/systemd.service.html)：独立工作目录、同一正式app、整个进程组退出、Restart=no，启动不恢复旧task。渲染器只产生本工程副本，不安装/enable服务。人工安装后unit启动成功仍不是设备健康或物理arm。
- **Borrow** [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html)的SWD编程/verify语义；实际烧录不在本轮执行。固件提供独立flash脚本与manifest，默认先显示命令；确切工具命令见firmware.md。拒绝无verify的写入和以收到UART状态替代固件身份核验。
- **Reject** systemd自动重启后重放任务、硬件入口伪设备回退、在ROS executor调度500Hz，以及为了部署引入新服务编排框架。

查阅日期2026-11-02。官方网页有Anubis时读取同一官方文档库原始rst；ST旧UM2237链接已重定向到新文档站，不假称已取得旧PDF。主机验证只覆盖脚本/渲染与拒绝x86部署，未运行Pi ARM64安装或真实烧录。
