# 本轮交付索引

仓库`models/minisegway/v1_hardware/`为唯一演进源。桌面V1_Hardware_Ready_Platform为独立逐文件SHA核验副本，不维护第二份设计。当前采购、加工和带电运动HOLD；以qualification.json及final_report.md为准。

- 制造资料：mechanical/的design.json、9件STEP/DXF、孔表、assembly.md和全机主要部件包络；未闭合接口见remaining_interfaces.json。
- 电气资料：electrical/的原理图/库/网表、连接与端子CSV、driver_configuration.md；保护阻断见release_status.json。
- 可搬运默认未使能固件：firmware/release/，包含ELF/BIN/HEX、所用header、SHA manifest与许可证。
- 未接受的实体几何模板：pi/geometry_template/；须在本机仓库重导绝对路径并提供真实标定，不能把WSL路径直接用于Pi。
- Pi/firmware验证及固定软件联调摘要随副本保存；完整原始成功/失败、源码与有效构建目录保留在仓库build_run/。运行命令从同一仓库执行，桌面副本不包含完整ROS安装态或第三方依赖。

报告中的跨工程相对链接按仓库布局解释；副本字节与仓库相同，不单独改写链接。正式入口、部署与首次调试顺序见父目录pi_deployment.md和commissioning.md。此交付不是实体烧录/输出/平衡通过。
