# 空间 DDS 首帧问题：有限调查

2026-10-27。范围是原 `verify_spatial_protocol.py` 的软件协议夹具，不是实体设备、长期 DDS 稳定性或 SOCIAL 运动资格。生产 reader、QoS、120ms 时间门限、消息合同和生命周期未修改。

## 结论与边界

原夹具把 discovery graph 中出现一个订阅者当作单次首帧可以被实际 reader 收到的证明。正常网络权限下，一次带事件记录的原流程在第4项 `wrong_frame` 重现了旧第6项的同类故障：首份有效帧已经调用 publish，但实际 reader 的 callbacks/accepted 均为0，10s后 startup timeout，尚未注入 wrong_frame 故障。因此问题不依赖 uncertain_mapping 的数据、不在 reader 的数据 gate 内，也不是 fault injection 后的生命周期处理。

发送当时 state 与 clock 的 graph count 均为1，但 endpoint 的 node name 仍为 UNKNOWN，尚无当前 reader diagnostics；后续才收到其 ERROR diagnostics。该证据说明 **graph match 不足以证明夹具的端到端就绪**。本次没有抓取 RTPS 数据包，不能进一步断言哪一层 DDS/SHM/UDP 包丢失，也不能追溯指定旧两次失败的精确底层原因。UNKNOWN 本身是观察，不能作为丢帧原因。

修正只在 fixture：等待当前子进程 PID 的现有 diagnostics，其 stamp 必须证明该 reader 已实际接收20ms `/clock`，随后只发一次有效 BalanceState；没有重发 state，没有增加 reader startup timeout，没有吞掉拒绝。为取得这份证明，fixture 最多5s重复发布同一个20ms clock，时间不前进；若没有证明直接失败。10项中均用了4份相同 clock，graph match 后约215–221ms取得证明。它不是固定延时调参，也不是生产 fallback。

一次完整正常网络运行 `observed_readiness` 中10项全部通过。每项恰一份有效 state；前8项恰两次callback、1接纳/1拒绝，后2项只有1次有效callback后由原 watchdog 检测 clock超时/重复publisher。原 rejection 字符串与无新 odometry 断言保持。该结果支持修正后的10项协议夹具通过，不宣称所有 discovery 条件永久稳定。

## 有限实验与原始证据

所有目录均位于本工程 `results/spatial_dds/`，未覆盖上一轮的两份失败。

| 实验 | 结果 | 用途 |
| --- | --- | --- |
| `diagnostic_legacy/` | 10项运行完，但网络沙箱 `getifaddrs`/UDP socket 为 EPERM | 保留环境负结果；其传输条件不同，不能替代正常网络认证 |
| `diagnostic_network/` | 原流程 FAIL，第4项首帧 reader callbacks=0/accepted=0 | 正常网络、仅加诊断的单次复现；driver完整日志在邻接 `diagnostic_network_driver.txt` |
| `observed_readiness/` | 一次10项 PASS | 仅修fixture就绪证明；driver日志在邻接 `observed_readiness_driver.txt` |
| `analysis.json` | 逐项启动/clock证明/首帧到odom时间、reader计数、输入SHA | 独立从实际事件和reader日志复算 |

`events.jsonl` 保留每项子进程启动、endpoint GID/QoS、state/clock匹配、当前PID diagnostics、首次发送、首次结果及完成事件。有效state的DDS publication sequence同时保留在故障退出前的真实reader trace中。publish事件证明调用位置，实际reader callback/odom才证明数据到达。

运行解释器为 `/home/kylian/projects/CompanionBot/.venv/bin/python`，Python3.12.3；同解释器 `-m pip` 属于项目venv。使用 `scripts/env.sh` 与现有安装态C++ ELF。正常网络两次运行通过工具的 `require_escalated` 自动审查获得本地socket权限，未操作GUI、未触发运动、未发送外部消息。

复现修正后的fixture：

```bash
source scripts/env.sh
.venv/bin/python tools/verification/verify_spatial_protocol.py \
  --output-dir models/minisegway/social_navigation_reliability/results/YOUR_SESSION/spatial_protocol
```

`--legacy-startup` 仅保留旧固定sleep方式作诊断，不能用于正式回归结论。不要为取得有利结果不断重跑。本分支按“一次正常网络原流程复现＋一次修正后的完整10项”停止。

## 修改与取舍

唯一源码修改为 `tools/verification/verify_spatial_protocol.py`：增加当前reader diagnostics就绪证明、JSONL阶段证据、可选domain与旧方式诊断开关；删除两个未使用import。复用原reader已有PID diagnostics，不增加生产ACK协议或第二reader，不切换中间件、不加可靠state重试。现有 `verify_social_gate0_time.py` 导入的 `state`/`stamp` 签名保持。

底层首次best-effort数据未到的精确transport机制仍未调查到包级；这不妨碍夹具先证明真实reader就绪，但必须与“修复DDS生产缺陷”的说法区分。没有新增任何长期稳定性承诺。
