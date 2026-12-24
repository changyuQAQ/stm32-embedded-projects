/**
 * @file    foc_config.h
 * @brief   全部硬件映射与整定参数 —— 唯一的参数来源
 *
 * 每个数值都是台架实测标定出来的, 改之前先看它后面的判据。
 * 完整推导与 A/B 实测记录在项目根目录的 移植报告.md。
 *
 * 硬件映射:
 *     A 轴: TIM3 PC6/PC7/PC8    I2C1 PB8/PB9     ADC1_IN8/IN9   PB0/PB1
 *     B 轴: TIM4 PD12/PD13/PD14 I2C2 PB10/PB11   ADC1_IN6/IN13  PA6/PC3
 * 两颗 AS5600 都是固定地址 0x36, 所以必须各占一条 I2C 总线。
 */
#ifndef FOC_CONFIG_H
#define FOC_CONFIG_H

#include "stm32f4xx.h"

/* Flash 分区: 本工程是 A 区 APP, 起始 0x08008000(B 区 BootLoader 占 32KB) */
#define FOC_APP_START           0x08008000u

#define FOC_AXIS_NUM            2u
#define FOC_AXIS_A              0u
#define FOC_AXIS_B              1u

/* ---- 母线电压与 Uq 幅值上限 ----
 * 4.0V 是"转得动"与"不烫手"的折中: 2V 跑高速会失步, 5V 静止堵转 4.9W 烫手。
 * 4V 空载顶速 62.6 rad/s。 */
#define FOC_BUS_VOLTAGE         12.0f
#define FOC_VOLTAGE_LIMIT       4.0f

/* ---- 电机 / 编码器 ---- */
#define FOC_DEFAULT_PP          7
#define FOC_PP_MIN              1
#define FOC_PP_MAX              64

#define FOC_ENC_ADDR8           0x6Cu    /* AS5600 8 位地址(0x36 << 1), 两轴相同 */
#define FOC_ENC_REG_STATUS      0x0Bu    /* bit5 = MD 磁铁在位 */
#define FOC_ENC_REG_CONF        0x07u    /* CONF: 高字节 0x07(bit1:0 = SF), 低字节 0x08 */
#define FOC_ENC_SF_MASK         0x03u
#define FOC_ENC_REG_RAW_H       0x0Cu    /* 0x0C/0x0D = 12 位原始角 */
#define FOC_ENC_STATUS_MD       0x20u

/* ---- 编码器采样节拍 ---- */
/* 控制环 / 武装轴 / 同步主机的采样周期 */
#define FOC_ENC_PERIOD_US       1000u
/* 未武装时的重探周期。★ 必须低频: 一次失败读要走满 I2C 超时(~5ms),
 * 每轮都试会把主循环拖死, 串口命令都收不进来。 */
#define FOC_ENC_PROBE_US        500000u
/* 停止态且不参与同步时的位置跟踪周期(50Hz, 只为人看得见转子在动) */
#define FOC_ENC_IDLE_TRACK_US   20000u
/* 同步主机掉线后的重探周期: 它的位置就是从机的目标, 等半秒等于让从机落后半秒 */
#define FOC_ENC_PROBE_MASTER_US 50000u
/* 连续读失败多少次判掉线。不取 1: 偶发一次 NAK 不该让电机掉线 */
#define FOC_ENC_FAIL_LIMIT      8u
/* 单拍允许的最大机械角增量(rad)。1kHz 下真实运动每拍 <=0.02rad, 取 1.0 留
 * 50 倍余量; 超过它只可能是脏样本 */
#define FOC_ENC_JUMP_MAX        1.0f
/* 采样间隔超过它(us), "相邻两拍只隔 1ms" 这个前提就不成立了 —— 此时大增量是
 * 【基准过期】而不是脏数据, 必须重建而不是丢弃 */
#define FOC_ENC_GAP_MIN_US      2500u
/* 连续多少拍被判脏后强制重建基准。丢弃分支不更新基准, 没有这一条会永久冻结 */
#define FOC_ENC_JUMP_RUN_MAX    3u
/* 总线恢复(重初始化)最小间隔。500 次/秒已远超真实需求, 同时把开销钉在 2% 以内 */
#define FOC_ENC_RECOVER_US      2000u

/* ---- 过零判定门限(随采样间隔缩放) ----
 * 常数 0.8*2pi 对 1kHz 太宽: 被干扰的样本落在对面 1.25rad 扇形里就会被当成
 * 正常过零, total 直接跳一圈(从机跟着转一整圈)。
 * 现在: 门限 = 2pi - clamp(100rad/s * gap, 0.05, 2.0)。判据 'T v' 自检 bit 0x10 */
#define FOC_ENC_WRAP_MAX_RAD_S  100.0f
#define FOC_ENC_WRAP_MIN_RAD    0.05f
#define FOC_ENC_WRAP_MAX_RAD    2.0f

/* 连续多少次"读成功但 MD=0"才认定磁铁真不在。读失败必须不表态(见 magnet_state
 * 的三态), 否则一次总线抖动就是一次 3 秒对齐 + total 清零 */
#define FOC_MAGNET_FAIL_LIMIT   5u

/* ---- I2C 总线速率(A/B 两条共用) ----
 * ★ 这不是外设细节: 一次 2 字节读在线上约 54 bit, 100kHz ≈ 490us,
 *   400kHz ≈ 125us。闭环已走非阻塞事务(占用总线但不阻塞主循环), 但总线
 *   占用时间仍决定控制节拍的余量。
 *
 * ★★ 400kHz 在本板(2026-10-24 实测)会让速度环持续振荡, 必须用 100kHz ★★
 *
 *   症状不是"总线报错", 而是【转子在目标速度附近来回晃】: 1 rad/s 时 w 在
 *   0.37~2.26 之间摆, 3 rad/s 时 0.21~5.91, 5 rad/s 时 3.39~6.04。看起来像
 *   增益整错了, 但 T 转储逐字节与 v1 相同 —— 参数不是原因。
 *
 *   机理(用 'G' 的 dt/age/bad 三个字段定位的):
 *     400kHz 下电机一上大电流, I2C 就偶发 NAK -> 读失败 -> 该 ms 没有新样本
 *     -> 加窗测速选不到 20ms 内的点, 窗口被拉长到 dt=39ms(正常 20.2ms)
 *     -> 反馈延迟翻倍 -> 速度环相位裕度不够 -> 振荡。
 *     实测: 400kHz 时 bad=3 rec=3 age=38ms dt=39ms; v1(100kHz) 是 bad=0 age=1ms dt=20.2ms。
 *
 *   稳态速度峰峰值(同一块板, 同一段程序, 只改这一行):
 *     target     400kHz      200kHz      100kHz      v1原项目(100kHz)
 *     1 rad/s    1.885       0.858       1.653       0.691
 *     3 rad/s    5.701       1.838       0.681       0.669
 *     5 rad/s    2.649       0.806       0.837       1.374
 *   => 100kHz 与 v1 完全一致; 200kHz 仍有毛刺; 400kHz 不能用。
 *
 *   代价(实测): 主循环 400kHz 一轴 53.7kHz -> 100kHz 一轴 23.8kHz。
 *   ★ 双轴那一档在【阻塞读】时代只有 0.98kHz(两笔事务串成 980us/ms, 余量为零)。
 *     现在读事务已改非阻塞(hw_i2c_start/poll), 双轴 24~27kHz、Ts_max 0.15ms,
 *     这个代价基本消失了 —— 但总线上占的 980us/ms 是物理开销, 不会变。
 *
 * AS5600 支持标准 100kHz 与快速 400kHz(1MHz 需特殊总线条件, 本板不走)。
 * 改这里必须复核: bad/rec 不涨、dt 保持 0.0200 且不漂到 0.039、稳态 w 的 pp 不涨。
 * ★ 想上 400kHz 请先加两路 I2C 的上拉强度(或缩短走线), 不要只改这里。 */
#define FOC_I2C_CLOCK_HZ        100000u

/* 一笔读事务的放弃门限(us)。
 * ★ 读事务已经改成非阻塞(发起 -> 中断推进 -> 主循环收结果), 所以这个门限
 *   【不再影响主循环速度】, 只决定"多久判一次总线坏了":
 *     一次 2 字节读在 100kHz 上约 490us, 5000us 是它的 10 倍, 够了 ——
 *     再长只会让"编码器掉线"的发现变慢。
 * ★ 阻塞接口 hw_i2c_read() 不用它, 用 HW_I2C_TIMEOUT_SPINS 自旋计数。 */
#define FOC_I2C_TIMEOUT_US      5000u

/* ---- 测速 ----
 * 加窗窗口【时间】(us)。@1ms 采样、1rad/s 时一个周期只走 0.65 个码,
 * 单点测速的量化误差就有 1.53 rad/s —— 必须加窗。
 * ★ 窗口同时是【滞后】的主要来源: 两端点差分给出的等效群延迟 ≈ 窗口/2。
 *   故它是可调量('T w <ms>'), 上限受样本环容量约束(40 个样 = 40ms)。 */
#define FOC_VEL_WIN_US          12000u
/* 窗口样本环容量: 40ms 需 40 个, 也是 'T w' 的硬上限 */
#define FOC_VEL_WIN_N           40u
#define FOC_VEL_WIN_MIN_MS      4u
#define FOC_VEL_WIN_MAX_MS      40u

/* ---- 速度估计器 ----
 * 0 = 两端点差分(窗口首尾各取一点)
 * 1 = 窗内最小二乘斜率(默认: 同样窗宽噪声更低, 用真实时间戳)
 * 2 = 临界阻尼跟踪 PLL 观测器(适合低速观测, 'T e 2 [<bw_hz>]') */
#define FOC_VEL_EST             1u
#define FOC_VEL_PLL_BW_HZ       35.0f   /* 18Hz 群延迟 ~17.7ms 实测 3rad/s 自激; 35Hz(~9ms) 稳定 */
#define FOC_VEL_PLL_BW_MIN_HZ   2.0f
#define FOC_VEL_PLL_BW_MAX_HZ   80.0f

/* ---- AS5600 内部慢速滤波(SF) ----
 * 出厂默认 00 = 16x, 阶跃建立 2.2ms; 每档减半(01=1.1 / 10=0.55 / 11=0.286ms),
 * 代价是输出噪声从 0.015° 涨到 0.043°(1σ)。
 * ★ 0xFF = 【不碰】: 上电不去改器件配置(默认值)。
 * ★ 写的是【易失】配置, 掉电即恢复出厂值; 绝不写 0xFF(BURN) —— 那是 OTP 固化。
 * ★ 2.2ms 相对 160ms 的反馈总滞后只占 1.4%, 所以它只在小窗口下才有意义,
 *   改之前先看 'T' 报告里的 est/win: 窗口降到 10ms 以下再考虑动它。 */
#define FOC_ENC_SF              0xFFu

/* ---- 速度环 ----
 * LPF / Kp / Ki 是【一组】, 必须整组换。单动任一都会发散 —— 这是三条实测出来的
 * 组合(括号里是 1rad/s 稳态真实车速的 50ms 窗 pp, 由 tools/_lowspd.py 量):
 *     0.15s / 0.40 / 1.0   反馈总滞后 ~160ms, pp 1.85   <- 旧值(换估计器前的最优)
 *     0.04s / 0.40 / 1.0   反馈总滞后 ~ 30ms, 直接失稳(pp 39, 整机来回甩)
 *     0.06s / 0.30 / 0.8   反馈总滞后 ~ 36ms, pp 0.65   <- 现值
 *  非单调的原因: 滞后压下去之后, 环在低速纹波(齿槽/粘滑, 约 5Hz)上的增益高了一个
 *  数量级, 同一组 Kp 就从"跟不上"变成"过头"。所以【滞后与增益必须一起改】, 而且
 *  前馈里的负阻尼支路要先处理掉(见 foc_control.c 的 friction_ff 调用处)。
 *  ★ 判据: pp/mean 下降、stall% 归零、且 1/2/3 rad/s 三点都不振荡。 */
#define FOC_VEL_LPF_TF          0.06f
#define FOC_VEL_KP              0.30f
#define FOC_VEL_KI              0.8f
#define FOC_VEL_KD              0.0f
/* 积分上限占 Uq 上限的比例: 只许它消静差, 不许它在 ramp 期间主导输出 */
#define FOC_VEL_I_FRAC          0.25f
/* 目标与实测都在 0 附近时的死区(rad/s), 压测速噪声, 防直流励磁 */
#define FOC_VEL_DEADBAND        0.15f

/* ---- 减速前馈: 减速时提前泄掉积分 ----
 * 实测 9->1: 稳态 uq 0.46V 几乎全来自积分, 减速全程 uq 从未接近 -4V ——
 * 不是力矩不够, 是积分挡着。三条同时成立才削, 所以稳态一次都不触发。
 * 效果 9->1: 0.56 -> 0.46s */
#define FOC_VEL_UNWIND_K        0.88f   /* 每拍保留比例(1ms 一拍 -> 8ms 衰到 1/3) */
#define FOC_VEL_UNWIND_EB       0.45f   /* 触发门限 rad/s = 3 倍测速死区 */

/* ---- 库仑摩擦前馈 ----
 * 纯 P 环要出力必须先有误差, 而 |err| < 摩擦/Kp ≈ 0.6~0.8 rad/s 区间里 P 项
 * 推不动 -> 积分攒够 -> 挪一下 -> 过头 -> 再攒, 就是顿挫。
 * ★ 定向取【指令速度】: 取实测速度时前馈斜率 Fc/WSIGN(1.0) > Kp(0.4),
 *   净反馈为正 -> 极限环被放大(surge 6.1 -> 10.0)。 */
#define FOC_VEL_FF_FRIC         0.30f
/* 定向斜坡的满量程速度(rad/s)。★ 它同时是【抖动放大器】的门限, 不只是"多快算满"。
 *   SYNC 从机的目标来自主机的【实测】位置, 主机静止时读数仍有 ±1 码(0.0015 rad)
 *   抖动; 差分 + 0.2 低通后 ff_vel 会瞬时到 0.3 rad/s —— 0.15 的门限让库仑前馈在
 *   纯抖动上直接打满(0.24 V), 把从机推得来回蹭。
 *   台架(24 次定位, 主机静止时从机 pos pp): 0.15 时最坏 0.0352 rad(2°);
 *   0.6 时最坏 0.0123 rad(0.7°), 发作次数不变(21%)、幅度降到 1/3。
 * ★ 代价: 主机慢速(<0.6 rad/s)移动时库仑前馈只出一部分 -> 慢速跟随滞后变大,
 *   这一项没有重新量化过。 */
#define FOC_VEL_FF_WSIGN        0.60f
#define FOC_VEL_FF_WFADE        2.75f
/* 淡出项专用的【慢】速度低通(s)。与速度反馈低通(lpf)分开: 反馈要快(惯性小),
 * 而淡出项只需要知道"转子现在是不是已经冲过头了", 看快了就会跟着低速纹波一起
 * 摆 —— 那是一条负阻尼支路(-Fc/WFADE = -0.109 V/(rad/s))。 */
#define FOC_VEL_FF_TAU          0.15f

/* ---- 反电动势前馈: uq += k1*w + k2*w|w| + b*sgn(w) ----
 * 治"转速设定值追不上"(目标 60 只到 54.46: 积分被 25% 限幅钉死, 剩余电压
 * 只能由 P 项出)。二次项是主项。★ 取 cmd 不取实测, 否则又接一条反馈。 */
#define FOC_BEMF_FF_K1_A        0.021016f
#define FOC_BEMF_FF_K2_A        0.000631f
#define FOC_BEMF_FF_B_A         0.2095f
#define FOC_BEMF_FF_K1_B        0.019891f
#define FOC_BEMF_FF_K2_B        0.000610f
#define FOC_BEMF_FF_B_B         0.2294f
#define FOC_BEMF_FF_MIN_W       3.0f

/* ---- dq 电流环(最内环, 默认关) ----
 * 默认关的理由: Ki=25 重扫后只是"不再输给电压环", 尚未证明"值得赢";
 * 而且它只覆盖 VEL 模式。'T c 1' 随时可比。
 * ★ Ki 是连续域增益, 不随采样率改 —— 按 Ki ∝ 1/Ts 放大会自激。 */
#define FOC_CUR_ENABLE          0u
#define FOC_CUR_KP              2.0f
#define FOC_CUR_KI              25.0f
#define FOC_CUR_KD              0.0f
#define FOC_CUR_ID_KP           2.0f
#define FOC_CUR_ID_KI           200.0f
/* 电流反馈低通(s)。相电流噪声底 0.16App, 低速目标电流只有 0.02~0.1A */
#define FOC_CUR_LPF_TF          0.01f
/* 积分单独限幅 + 输出饱和冻结积分, 两条必须同时在 */
#define FOC_CUR_I_FRAC          0.25f
#define FOC_CUR_ANTI_WINDUP     1u
#define FOC_CUR_ID_REF          0.0f
#define FOC_CUR_IQ_MAX          0.35f
/* 电流环模式下的速度环增益(A/(rad/s), 量纲与电压环不同) */
#define FOC_VEL_KP_IQ           0.20f
#define FOC_VEL_KI_IQ           0.0f

/* 速度指令加速度上限(rad/s^2)。2.0 时 0->9 要 4.5s(用户觉得"等好几秒");
 * 20 实测无超调(峰值 8.67)且 0.98s 到速 */
#define FOC_TARGET_ACCEL        20.0f

/* ---- 位置环(单环纯 P) ----
 * 串级(位置->速度)实测会在目标附近持续来回晃、uq 顶 -1.44V 不放。
 * ★ Ki 必须 0: 被控对象里已有积分器, 再加就是双重积分 */
#define FOC_POS_KP              5.0f
#define FOC_POS_KI              0.0f
#define FOC_POS_KD              0.0f
/* 阻尼项(与转速反向), 治低速跳跃与到位来回抖。用未滤波的 20ms 加窗速度:
 * 它已足够平滑(1 码 = 0.077 rad/s), 再滤只会让阻尼滞后 */
#define FOC_POS_KD_DAMP         0.06f

/* ---- POS 指令轨迹(限速 + 限加速参考) ----
 * "短距离猛冲"不是增益问题, 是【阶跃目标 + 纯 P】没有速度上限:
 * 0.1rad 行程峰值 5.16 rad/s; 加轨迹后 1.56 */
#define FOC_POS_TRAJ_ON         1u
#define FOC_POS_TRAJ_VMAX       20.0f
#define FOC_POS_TRAJ_ACC        100.0f

/* 同步专用位置增益。★ 曾提到 8 想压滞后, 结果从机以 2~3s 周期自持振荡 ——
 * 宁可留一点匀速跟踪滞后, 也不能振荡 */
#define FOC_SYNC_KP             5.0f

/* ---- 位置/同步共用的跟随质量 ----
 * 纯 P 跟动目标必然有 err = v/Kp 的滞后。把"跟上这个速度需要的出力"直接前馈
 * 进去, 滞后与速度几乎无关。ff: 0.06 -> -29%, 0.12 -> -63%, 0.20 开始过补 */
#define FOC_POS_FF_GAIN         0.12f
#define FOC_FF_ALPHA            0.2f    /* 前馈速度差分的一阶低通(约 5ms) */
#define FOC_FF_VMAX             30.0f   /* 单拍限幅, 只拦重建基准造成的一次性异常差分 */
/* 前馈总缩放(只作用于 SYNC)。0.8 是实测最优点: 0 留下 0.042rad 静态错位 */
#define FOC_FF_SCALE            0.8f

/* 受限积分(消静摩擦残差)。POS 停在固定点, 没有它永远差 0.032rad 不判到位 */
#define FOC_POS_I_GAIN          0.5f
#define FOC_POS_I_FRAC          0.06f   /* 6% x 4V = 0.24V */
/* 死区内积分: 衰减 + 夹到 3%。死区内"冻住却照样输出"是同步原地震荡的根因 */
#define FOC_POS_I_HOLD_DECAY    0.95f
#define FOC_POS_I_DEAD_FRAC     0.03f
/* 同步环自己的积分增益, 默认 0(实测关掉后 err_pp 小 12~24%) */
#define FOC_SYNC_I_GAIN         0.0f

/* ---- 到位判据 ----
 * 连续 200 拍都在 ±0.03rad 内才算到, 避免"恰好扫过目标"就误判到位 */
#define FOC_POS_ARRIVE_RAD      0.03f
#define FOC_POS_ARRIVE_N        200u
/* 同步死区与滞回: 主机静止时位置读数有 ±1 码抖动。
 * 进入门限 = db * ENTER_FRAC, 退出门限 = db * EXIT_FRAC(施密特触发防边界抖动)。 */
#define FOC_SYNC_DEADBAND_RAD   0.03f
#define FOC_SYNC_DB_ENTER_FRAC  0.85f
#define FOC_SYNC_DB_EXIT_FRAC   1.15f

/* 同步前馈速度死区(rad/s): 主机静止时 ±1 码差分经 0.2 低通后仍可达 ±0.31 rad/s,
 * 连续死区减去该噪声底后再送入粘性/库仑前馈, 消除静止锁定期间的误触发震颤。 */
#define FOC_SYNC_FF_DEADZONE    0.25f

/* 死区内还剩多少刚度(软死区系数)。误差在死区内时乘这个系数再进 P 项:
 *   0   = 硬死区(原行为): 死区内误差【当 0】, 环在那里是开环的 —— 转子在
 *         ±deadband 里"自由", 落点由齿槽/静摩擦决定(实测偶发 0.014 rad 高频蹭)。
 *   1   = 死区只用于判到位/积分/前馈选路, 不再屏蔽误差(P 全程有效)。
 *   >1  = 死区内放大等效 Kp; 死区【外】仍是 FOC_SYNC_KP, 跟踪段不放大。
 * ★ 只在 SYNC 上生效: POS 的 deadband 结构上就是 0, 走不到这一支。
 * ★ 上限别乱给: 等效 Kp = Kp*k, 而 Kp 直接提到 8~10 曾实测 2~3 s 自持振荡。
 * ★★ 实测结论: 这个方向是错的, 默认必须是 0 ★★ 台架 18 次定位、主机静止后用
 *   'D' 环量从机 pos pp > 0.004 rad 的比例: 0(硬死区) 17% / 1.0 28% /
 *   2.5 83%(此时 uq 常年 0.35 V 在摆)。死区里"不出力"恰恰是它不抖的原因 ——
 *   一给刚度就能把转子推过齿槽, 推过去又推回来, 变成自持抖动。
 *   留这个旋钮是为了让"死区太小"这个假设可以被【复现地否掉】, 不是让人往大调。 */
#define FOC_SYNC_SOFT_DB        0.0f

/* ---- 输出级斜率(V/s) ----
 * 20 时满幅 4V 要 200ms, 比电机慢 -> 锯齿。80 是平台区偏稳的一侧
 * (err_pp 0.0306 -> 0.0154)。★ 上限 500: 再大等于取消斜率, 换向尖峰会回来 */
#define FOC_UQ_SLEW_V_PER_S     80.0f

/* ---- 对齐(编码器零电角度 + 方向自动判定) ----
 * 三步各 1000ms, 用状态机不用 Delay_ms —— 一个轴对齐时另一个轴照常跑 */
#define FOC_ALIGN_VOLTAGE       3.0f
#define FOC_ALIGN_STEP_MS       1000u
/* 方向判定阶跃(电角度 rad): pp=7 -> 机械 0.214rad ≈ 140 码, 远大于噪声 */
#define FOC_ALIGN_DIR_STEP      1.5f
#define FOC_ALIGN_MOVE_EPS      0.05f

/* ---- 热/过流保护(判据是 I_rms^2, 因为铜损 = I^2*R) ---- */
#define FOC_THERMAL_TAU         0.4f
#define FOC_THERMAL_DERATE_A    0.45f
#define FOC_THERMAL_HARD_A      0.90f

/* ---- 齿槽补偿 ----
 * 低速下 uq 很平(0.12~0.33V)而转速仍按位置摆 —— 扰动是【转角的函数】,
 * 加环增益补不掉, 只能按机械角前馈。
 * 标定: 开环固定矢量把虚拟角以 0.4rad/s 推一圈, dtheta = 实测 - 虚拟。
 * 运行时 uq += -scale*dtheta(raw)*dir。
 * ★ 表里存【角偏】不存电压, 这样 scale 可在线改而不用重标 */
#define FOC_COG_LUT_N           512u
#define FOC_COG_LUT_LSB_RAD     1.0e-5f
#define FOC_COG_CAL_VOLT        1.5f
#define FOC_COG_CAL_SPEED       0.4f
#define FOC_COG_CAL_TURNS       2u
#define FOC_COG_CAL_SETTLE_MS   150u
#define FOC_COG_SCALE_V_PER_RAD 9.0f
#define FOC_COG_GATE_RAD_S      10.0f   /* 平滑淡出: 0.7*gate..gate 线性归零, 覆盖 1~7 rad/s */
#define FOC_COG_VEL_ENABLE      1u      /* 1 = 速度环(VEL)也叠加齿槽前馈 ('T g <scale> <gate> <vel_on>') */

/* 调试采样环样本数('D')。320 拍 = 320ms, 够装下 0.1~1rad 的整段定位 */
#define FOC_DBG_N               320u

#endif /* FOC_CONFIG_H */
