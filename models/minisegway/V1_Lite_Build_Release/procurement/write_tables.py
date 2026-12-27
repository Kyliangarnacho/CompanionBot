"""Write procurement records; empty money fields are unknown, never zero."""
import csv
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HEAD = ['id', 'name_model', 'quantity', 'condition', 'platform_shop', 'product_url',
        'selected_sku_options', 'query_date', 'unit_price_cny_observed',
        'shipping_cny', 'line_total_cny_observed', 'stock_status',
        'datasheet_or_interface_source', 'compatibility_and_incoming_check',
        'alternative_and_conditions', 'formal_selection', 'procurement_status']
ROWS = []


def add(code, name, qty, sku, check, shop='未锁定国内店铺', url='', price=None,
        shipping=None, stock='待人工确认', source='', alt='无已验证可直接替换备选'):
    ROWS.append(dict(zip(HEAD, [code, name, qty, '全新', shop, url, sku,
        '2026-11-06', '' if price is None else price,
        '' if shipping is None else shipping,
        '' if price is None else f'{price * qty:.2f}', stock, source, check,
        alt, 'false', 'HOLD'])))


add('C01', 'Raspberry Pi 5 4GB DFR1118', 1, '4GB裸板',
    '核4GB启动/USB/SD/供电/风扇;无维修短路', 'DFRobot创客商城',
    'https://mall.dfrobot.com.cn/goods-3782.html', 1150, 0,
    '今日原页库存空;待确认', 'https://www.raspberrypi.com/products/raspberry-pi-5/',
    '微雪25837同4GB单独主机 https://www.waveshare.net/shop/Raspberry-Pi-5-4GB.htm 价库未知')
add('C02', 'Raspberry Pi Official Active Cooler SC1148', 1, '25939官方Pi5散热器',
    '导热贴/固定销/风扇接头;不是CM5', '微雪官网',
    'https://www.waveshare.net/shop/Raspberry-Pi-5-Official-Active-Cooler.htm',
    source='https://www.raspberrypi.com/products/active-cooler/')
add('C03', '64GB A2 microSD及USB读卡器', 1, '缺具体SKU',
    '全盘容量验证/Ubuntu24.04arm64启动;不假定已有')
add('C04', 'ST NUCLEO-G474RE MB1367', 1, '原装开发板含ST-LINK',
    'MCU身份/板修订/跳帽/SWD/VCP/复位/DISARMED;不能换G431',
    '力源芯城ICBase', 'https://m.icbase.com/class/product/6033974', 180,
    stock='搜索索引武汉库存3;原页超时待核',
    source='https://www.st.com/resource/en/user_manual/um2505-getting-started-with-stm32g4-series-nucleo64-board-stmicroelectronics.pdf',
    alt='同型DigiKey497-19491-ND https://www.digikey.cn/zh/products/detail/stmicroelectronics/NUCLEO-G474RE/10231585 价运待核')
add('C05', 'USB-A至micro-B数据线', 1, '0.5m屏蔽数据线',
    'ST-LINK枚举VCP/SWD;不是充电线')
add('M01', 'DFRobot FIT0186带编码器12V251rpm减速电机', 2,
    '12V251RPM18Kg.cm;43.8比;同批',
    '6mmD15.5mm轴;PCD31六M3入深≤3mm;堵转7A不是连续;5VAB;实测正交计数',
    'DFRobot创客商城', 'https://www.dfrobot.com.cn/goods-701.html', 119, 0,
    '索引有货;今日原页库存空待核',
    'https://www.dfrobot.com.cn/image/data/FIT0186/GB37Y3530-251R-dimensions.jpg',
    '亚博GM37-52030比无精确在售SKU不设直接替换')
add('M02', 'Pololu4035 DRV8874既有改板', 2, '4035成品及既有限流改板;不是裸芯片',
    'PMODE/IMODE/SLP/FAULT/CS和VREF;限流温升未实测',
    stock='无可靠国内现货报价', source='https://www.pololu.com/product/4035',
    alt='DRI0041双7A99元已REJECT:换向前>0.1s制动建议不兼容500Hz;无可放行备选')
add('M03', '90×15mm普通橡胶驱动轮', 2, '与8mm夹紧轮毂同套',
    '载荷/安装孔/偏置未闭合;不是麦轮或5.4mm扁孔轮')
add('M04', '8mm夹紧式轮毂', 2, '与M03同套孔位',
    '夹紧防滑/额定扭矩/面孔匹配未闭合')
add('M05', 'KP08内径8mm轴承座', 4, 'h15L55J42W13H29M4;不是KP006',
    '四座共轴;8mm孔/42距/轴高15;实际间隙载荷',
    source='https://www.yang-bearing.com/data/upload/pdf/20171122/1511305149.pdf',
    alt='Olimex BEARING-KP08中文DigiKey12.92仅比价 https://www.digikey.cn/zh/products/detail/olimex-ltd/BEARING-KP08/21662076 国内交付未知')
add('M06', '8mm成品光轴85mm', 2, '8mm公差配KP08;成品85mm',
    '直线度/端面/轴承配合;不用6mm销轴替代')
add('M07', '6→8mm夹紧弹性联轴器', 2, '名义OD20L25;6电机8承重轴',
    '额定峰值扭矩/夹紧长度/不顶中间件;不传轮载给电机')
add('M08', '8mm夹紧止动环', 4, '每根轴2只', '轴向定位不预压轴承')
add('A01', '6061铝底板220×320×3mm', 1, '按mechanicalDXF含孔/去毛刺加工',
    '材料/板厚/平面度;支架未定不下加工单', '本地图纸加工待报价')
add('A02', '6061动力板及电子板220×180×2mm', 2, '两件不同孔图;按mechanicalDXF',
    '动力板夹紧于分段柱;连接器散热净空及螺母可拧紧', '本地图纸加工待报价')
add('A03', '55×13×10mm轴承座垫块', 4, '两Ø4.5孔42距含加工',
    '高度平行度与底板同基准', '本地图纸加工待报价')
add('A04', 'FIT0186用37mm电机L支架', 2, 'PCD31及底板孔;SKU未锁定',
    '螺纹入深≤3mm;板厚/立面/孔位未核')
add('A05', '60×40×2mmIMU刚性载板', 1, '4438隔离柱及板安装孔',
    '可靠固定轴向明确;主SPI/DRDY可维修', '本地图纸加工待报价')
add('A06', 'M4×135mm柱及全套紧固件', 1,
    '4组分段支柱总净距135mm;加M4/M3/M2.5螺钉螺母垫片绝缘柱',
    '完整数量/螺纹长度/不短PCB不干涉轴')
add('S01', 'Adafruit4438 LSM6DSOX breakout', 1, '1528-4438-ND含排针',
    'WHO_AM_I/主SPI/INT1/3.3V/轴向;不能只买Qwiic线', 'DigiKey中文',
    'https://www.digikey.cn/zh/products/detail/adafruit-industries-llc/4438/11497501',
    98.83, stock='索引812;境内交付运费待核',
    source='https://learn.adafruit.com/lsm6dsox-and-ism330dhc-6-dof-imu/pinouts')
add('P01', '成品3S锂电池及BMS', 1, '条件4400mAh;尺寸电流未锁定',
    '12.6V满充/连续电流/质量/回灌路径;不得当已选可靠SKU',
    '京东亚博店铺需人工核', 'https://item.jd.com/10053435173242.html',
    stock='原页抓取失败待确认')
add('P02', '配套3S12.6V充电器', 1, '条件12V锂电池充电器2A;与P01匹配',
    '电压极性电流国标输入;不把充电器价当电池价',
    '京东亚博同商品待核', 'https://item.jd.com/10053435173242.html')
add('P03', 'DFRobot DFR1025 60W降压模块', 1,
    '含2P端子2和铝散热片;设5.1V',
    '9~15Vin;主动散热条件;Pi端纹波线损未实测', 'DFRobot创客商城',
    'https://www.dfrobot.com.cn/goods-3665.html', 75,
    stock='索引有货;实际价运库待核',
    source='https://www.dfrobot.com.cn/goods-3665.html',
    alt='DFR0753=55元6~14Vin5V8A仅3S备选不接14.6V铁锂;线损未闭合')
add('P04', 'Pi5V粗线电源连接及保险', 1, '短粗铜线熔断保护;连接器未定',
    '禁止同时两个5V源/USB反灌;末端电压实测')
add('P05', '母线再生保护模块及电阻电容', 1, '阈值及能量须匹配驱动电池',
    '满充/BMS断开不超压;TVS不能代替制动电阻能量保护')
add('P06', '总保险分支保险和绝缘座', 1, '额定DC电流匹配驱动线径含备件',
    '总保险近正极;不以保险替代精确限流')
add('E01', 'DC总电源开关', 1, 'DC电压电流浪涌额定匹配',
    '可接近;未知AC额定不能推DC额定')
add('E02', 'NC锁定急停及独立失能门', 1, '断线失能;独立Pi/ROS/Agent',
    '硬件SLP及MCUsense;复位不自动ARM;失能可能倾倒')
add('I01', '编码器缓冲及ADC分压/限流参考小件', 1,
    'SN74LVC14A5V→3.3V合同及转接板电阻电容',
    '四路编码器;ADC不可直连电池;阻值随最终驱动',
    source='https://www.ti.com/product/SN74LVC14A')
add('W01', '粗电源公共地信号线及带锁接头', 1,
    '电机16~18AWG信号24AWG含全部对接端热缩',
    '电池转接/线长/额定匹配;禁杜邦供电机')
add('T01', '万用表装配焊接工具及调试辅材', 1,
    '万用表/焊接/内六角/绝缘耗材',
    '不假定已有;示波器借用未确认', alt='先经用户确认拥有才可减去')
add('T02', '防倾倒及悬空支架软限位', 1, '首平衡必备;限位不碰轮',
    '承重/悬空及近地保护;不是手持机器人', '本地成品或图纸待报价')
add('R01', '国内运费辅材及价格波动预留', 1, '至少200元预留;非已观测运费',
    '逐单加实际运费;空值不等于0;不把预留当已花', '各商家结算汇总')

with (ROOT / 'BOM_Lite.csv').open('w', newline='', encoding='utf-8-sig') as handle:
    writer = csv.DictWriter(handle, fieldnames=HEAD)
    writer.writeheader()
    writer.writerows(ROWS)
print({'rows': len(ROWS), 'partial_observed_cny': round(sum(
    float(row['line_total_cny_observed'] or 0) for row in ROWS), 2),
    'complete_total_cny': None, 'PURCHASE_READY': False})
