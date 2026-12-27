# Pi、G474与IMU降本核查（2026-11-07）

推荐保留NUCLEO-G474RE，IMU改为有INT脚的8针GY-521/MPU6050；Pi5 4GB二手优先。完整报价还需与底盘、电源和固件合并，本文件不单独授予采购/运动资格。

| 项目 | 低/典型/保守预算，元 | 最高建议购买价 | 价格事实与执行方式 |
|---|---|---:|---|
| 二手Pi5 4GB裸板 | 750 / 850 / 950 | 950 | 近期二手挂牌观察衍生预算，**非已核实成交或多家固定4GB在售报价**；下单时人工确认。闲鱼搜“树莓派5 4G 4GB 无维修 能启动”；含已验散热/存储的套装优先抵扣对应辅件。 |
| 全新Pi5 4GB备用渠道 | 1150 / 1150 / 1150 | 1150且整车仍≤2000才买 | [DFRobot DFR1118](https://mall.dfrobot.com.cn/goods-3782.html)已观察人民币价；不是二手基准，无库存锁定。 |
| NUCLEO-G474RE完整板 | 175 / 180 / 210 | 210 | [淘宝同型号索引](https://tao.hooos.com/tag_stm32g474ret6.html)有175和210的普通标价；[ICBase](https://m.icbase.com/class/product/6033974)索引180。选MB1367、原G474RET6、板载ST-LINK/VCP；不是裸IC。 |
| GY-521 MPU6050 8针含INT | 8 / 12 / 18 | 20，不含另计运费 | 同型号多店普通在售索引6.38、8.25、11.62、14.25，预算取整并留小幅波动。拒绝无INT的4针板和串口角度成品。 |

二手Pi价格只找到2026-10-09的[闲鱼挂牌观察](https://post.smzdm.com/p/am934p9k/)及2026-09-20的[市场转述](https://www.sina.cn/gc/article/nismeri1946202.html)。没有可验证的成交订单，不把文中“成交”称谓变成项目已验成交。950是计划上限，不是声称观察到的固定卖家报价。若超价，先切换同规格卖家；若A整车实际结算仍超2000，按用户已授权的B推迟Pi，而非降级电机或供电。淘系2G/4G/8G混SKU的454/536等最低索引价已排除。

GY-521购买渠道：优先[优信电子普通标价8.25](https://tao.k7dj.com/goods-xW5zVYOcktqaog3r3qFQ6YuAt9-Mw0WW4F4eKxzA6kUX.html)，备选[泽杰普通标价11.62](https://tao.k7dj.com/goods-xW5zVYrSktqaog3r3qFQWOhAt9-NeRBBoc2BrwXe0biw.html)。同规格比价另见[YourCee 6.38](https://tao.k7dj.com/goods-wrKRR38SgtDX8naKQyToBRHbtd-DokRR8I6wok7K8rs6.html)、[WGSD 14.25](https://tao.hooos.com/goods_kgr3AZMtYta4qgomMWcG6QiPtJ-aAZjjVSYeaYMdaRcq.html)。这些是购物索引返回的普通在售字段，未验证结算库存；没有采用多件凑单价、券后价或过期优惠。

G474国产核心板确实有低价：[优信RCT6/RET6混SKU核心板](https://tao.k7dj.com/goods-aRxwPMWQtotMYR4P4aaiQz5sjty-WkRwwpuXdNYAva2cd.html)显示普通51、优惠47。但不能确认47对应RE而非RC，也没有所售板修订的准确原理图/引脚，ST-LINK和USB串口另需购买。因此本次**不选择未知板型**，而不是否认国产板可用。

IMU驱动用原厂寄存器定义，复用原估计器。MPU6050为400kHz I2C；AD0接地时地址0x68，WHO_AM_I寄存器0x75的身份0x68；从0x3B一次读取14字节、big-endian有符号加速度/温度/陀螺原始量。量程、SI转换、DRDY/source-time与断流必须显式适配，不直接套LSM6DSOX SPI。原作者资料可读镜像：[InvenSense寄存器手册rev4.0](https://cdn.sparkfun.com/datasheets/Sensors/Accelerometers/RM-MPU-6000A.pdf)、[产品手册rev3.1](https://cdn.sparkfun.com/datasheets/Components/General%20IC/PS-MPU-6000A.pdf)。原TDK旧PDF地址已重定向新站，未把重定向页当已读PDF。

到货检查：Pi确认型号/4GB、实际系统启动、全部USB、SD读写、网络、散热和 intended 5V供电下欠压；G474确认芯片与修订、ST-LINK/SWD读回、VCP/复位和默认DISARMED；GY-521确认8针INT、3.3V电平/上拉、0x68身份、DRDY、静止与六面重力/角速度符号。错芯片、维修板、假容量或传感异常退换，不修改安全门槛掩盖。

逐源价格类型、日期、限制及预算推导正本：[market_compute_sensors.json](market_compute_sensors.json)。
