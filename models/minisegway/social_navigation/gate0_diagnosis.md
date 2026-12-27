# Gate 0：原生空间 reader 整数时间边界

## 范围与原失败

本调查只改变唯一 `companionbot_control/spatial_state` reader 的时间表示与有界诊断，不改变 source producer、120 ms 合同、MCU deadlines、ReferenceBlock、控制律或导航权限。原 RGB-D `bookstore_8hz_shm2` 的失败和 producer 原始数据继续原地保留；当时没有失败 reader 的 old/new tuple，不能恢复其确切原因，也不能把独立 probe 收齐等同于该 reader 收齐。

本轮证据根为 `results/gate0/`。`diagnostic_02` 在修改时间比较前，实际 Bookstore+RGB-D+原 YOLO/ByteTrack+C++ spatial/person reader 运行30 s，spatial reader实际接收并接纳1500/1500，最大20 ms间隔，无拒绝、正常退出。这一次成功本身不能解释旧失败。

`diagnostic_01` 在第一次诊断构建未成功时启动了旧安装态 ELF；受 sandbox socket 限制，日志有 UDP EPERM，但原 FastDDS SHM 仍交换了真实数据，30 s pipeline 返回成功。这是构建/环境过程证据，不进入最终固定软件10次验收，也不应称作“无数据”或无条件稳定性通过。初次诊断构建的整数类型编译错误已修正，build_logs保留原输出。

## 实际 reader 的有限假设区分

在真正 C++ reader 增加最多16条回调 ring：callback order、source epoch/sequence、Header sec/nanosec/int64 ns、old sequence/Header、dt_ns/dt_double、source秒、ROS整数ns、steady整数ns、DDS source/receive时间、DDS publication/reception序号和publisher GID。仅在间隔大于名义20 ms时记录gap；失效时输出ring和发现到的publisher owner；正常退出输出计数/最大接受间隔。DDS 时间与 ROS/source/steady 的数值只作为各自时钟域的provenance，不做跨域差值。

`verify_social_gate0_time.py` 是无plant、无motion权限的真实DDS协议夹具，实际向同一个生产 C++ ELF 发送两份 Header。为把“相邻gap”与“ROS/source窗口”分离，先用该reader diagnostics证明 `/clock=740000000 ns` 已覆盖，再送首帧，随后把 `/clock` 推至800000000 ns再送第二帧；不改两份source Header。

最初两个夹具尝试在实际clock覆盖建立前发首帧，reader正确以 `state_source_time_outside_ros_window` 拒绝，分别保存在 `time_boundary_before/` 和 `time_boundary_before_clock_matched/`。夹具改为等待实际reader diagnostics的clock覆盖；这是测试发现/同步修正，不是生产sleep调参或时间门限变更。

`time_boundary_before_covered/exact_120ms.txt` 提供确定证据：

| 字段 | 第一份 | 第二份 |
| --- | --- | --- |
| source sequence | 370 | 430 |
| Header ns | 740000000 | 860000000 |
| DDS publication sequence | 1 | 2 |
| reader callback order | 1 | 2 |

同publisher GID，`dt_ns=120000000`，`dt_double=0.1200000000000001`，实际reader报 `sequence_time_reversal_or_gap`。没有DDS中间发布，也没有乱序；这是实际 reader 的确定性表示层误拒绝。另两组 `120000001 ns` 和 `−1 ns` 均正确拒绝。这证明了实现缺陷；**不声称该夹具重新获得了旧shm2运行缺失的tuple，也不将旧失败追溯归因为已知事实**。

## 修复责任和复验

`SpatialSample` 在生产reader中携带原始 `header_ns`；`PlanarOdometry` 使用它判断正增及最大gap，已有数学处理继续使用原double运算。`SourceGate` 的ROS窗口和reader watchdog同样使用原整数时间，最大间隔由原0.12秒配置转换为120000000ns。无epsilon、无采集重打戳、无失效吞掉或自动重新初始化。无Header的历史ROS-free replay继续原秒语义，不能在一个流中切换表示。

`spatial_native_test` 已实际通过，包含恰120ms、超1ns、零/逆转、watermark保持及窗口边界。现有 `tests/test_native_spatial.py tests/test_spatial_state.py` 实际29 passed。修复后 `time_boundary_after/` 的同一实际DDS夹具：恰120000000ns产生两份odom，120000001ns和逆转仍拒绝且仅一份odom。

固定十次启动由 `verify_social_gate0.py` 顺序执行原 `verify_rgbd_pipeline.py`，每次30 s、同domain94、同RGB-D配置及FastDDS profile；每次前后核查Graph无遗留 `/clock`、TF、state/person publisher；核对安装ELF/库、原pipeline和参数SHA不变；任一失败即停止。实际batch结果以 `fixed_integer_10x30/summary.json` 为准。

**已实测完成：10/10独立干净启动，各30 s，共300 s。** 每轮reader实际接受1500份、拒绝0份、最大间隔20000000ns并正常CLOSED；累计15000份。每轮geometry/recorder/detector/simulation四个受监测进程退出码全为0，每轮前后Graph仅留独立probe、所检查publisher全为0，固定hash一致，原TF审计无异常。typed consumer有效双人帧逐轮为12/12/12/12/12/12/12/9/12/12；它们只证明该有限组合中存在有效观测，不证明连续8Hz有效人物感知，也不抹去全部过期/无效拒绝。

这个batch覆盖原失败的Bookstore RGB-D/空间组合，**不含Nav2或SOCIAL运动**。仿真保持无navigation ingress，RGB-D `motion_authority=false`；TF authority仍由原审计节点检查。该范围内成功不代替后续正式SOCIAL导航组合、长期运行、实体D435/Pi5或STM32验收。
