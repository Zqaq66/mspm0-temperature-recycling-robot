/*===========================================================================
 * Route guide:
 * - MS_CROSS 0: go straight through a junction and recover the center line.
 * - MS_CROSS +/-1: continuous 90-degree arc, direction fixed by the table.
 * - MS_CORNER +/-1: continuous arc after the line leaves the array.
 * - MS_TURN +/-90 or +/-180: continuous IMU-closed turn with line acquisition.
 * - Sensor events are raw; only the current route step decides their meaning.
 * - MISSION_DEBUG_STEPS=N runs the first N steps for staged hardware tests.
 *===========================================================================*/
#include "Mission.h"
#include "XunJi.h"
#include "ImuTurn.h"
#include "CornerCtrl.h"
#include "Motor.h"
#include "Timer.h"
#include "stdio.h"

#define MS_BLIND_SPEED   300    /* MS_BLIND 没给 PWM 时的直行速度 */

/* ---- MS_WORK 房间/工作区窗口 (2026-10-14 加语音播报后重定) ----
 * 这一行 = 车停在房间前, 整个工作环节允许占用的时间上限:
 *   语音开始播报 -> 等 WORK_PROMPT_MS (队员把手掌放上去) -> 测温/电量 -> 报"完成" -> 走
 * 必须 >= empty.c 的 WORK_PROMPT_MS + 测温耗时, 否则工作没做完就被推进下一步。
 * ★ 这是"往返 <= 60s"的主要开销 (4 个房间 × 这个窗口), 别随手往大调。 */
#define MS_WORK_ROOM_MS 5000

/* ---- MS_CROSS arg=0 "直行穿过" 的走法 ----
 * 盲走直行, 直到线重新回到阵列中间, 或到时限 —— 不用按车速标定固定毫秒数。
 * MS_THRU_MIN_MS: 至少盲走这么久 (先把口子的横杠甩到身后); MAX: 兜底上限。 */
#define MS_THRU_MIN_MS     150  /* 最短盲走 (ms) */
#define MS_THRU_MAX_MS    1200  /* 最长盲走 (ms), 到了就交回循迹 (防止一直找不到线) */
#define MS_THRU_MAX_BLACK    3  /* "线回来了"的判据: 压线路数 <= 它, 且都在中心那几路 */

/* ---- 起步保护 ---- 车就停在停车线(短横杠)上, 一上电 8 路全黑 -> 会被当成"到口子"。
 * 单击开始后先屏蔽判定这么久, 让车先离开停车线, 再开始认事件。 */
#define MS_START_GUARD_MS 1200

/*===========================================================================
 * ★ 怎么按场地填这张表 (2026-10-07)
 *
 * 0) 一句话: 表 = 【车按顺序走过的每一段】; 一行 = 一段路 + 一个"什么时候算走完"。
 *
 * 1) 先数场地上的"要停 / 要拐的地方" (地图: 项目7 图1):
 *      出发点(停车场) / 充电区 / 4 个房间口 / 1 个丁字口 / 2 个直角弯
 *
 * 2) 每段路用哪个动作:
 *      沿黑线走一段         -> MS_TRACK   (退出条件写"走到哪")
 *      不看线直走一段       -> MS_BLIND   (arg = PWM, 0 = 用默认 250)
 *      要定角拐弯           -> MS_TURN    (arg = 角度, 见第 4 条)
 *      停车等时间           -> MS_WAIT    (exit_arg = 毫秒)
 *      停车做事(测温/LORA)  -> MS_WORK    (exit_arg = 毫秒, room = 房间号)
 *      结束                 -> MS_END
 *
 * 3) 退出条件怎么选 (决定"这段路什么算走完"):
 *      MS_EX_ROOM   大面积黑 (>=6 路压线) = 房间口 / 工作区 / 充电区
 *      MS_EX_JUNC   判据同 MS_EX_ROOM, 只是名字贴切: 从支线出来撞上主线那个 T 字口
 *      MS_EX_CROSS  最左/最右压线 (现在只给屏看; 排路线用 MS_EX_ROOM / MS_EX_JUNC)
 *      MS_EX_TIME   计时到 exit_arg 毫秒
 *      MS_EX_TURN   转向做完 (MS_TURN 步用)
 *      MS_EX_LINE   指定的那几路重新压线 (exit_arg = 掩码, bit=0 表示压线; 例 0xC0 = bit6/7)
 *      MS_EX_NONE   自己不退, 只能靠 timeout_ms 兜
 *
 * 4) 四种"走法"分别怎么写 (★ 最容易填错的地方):
 *      普通直角弯      : 写一行 MS_CORNER, 【方向写死】: arg = +1 右拐 90 / -1 左拐 90。
 *                        ★ 循迹段已经【不会】自己转普通弯; 表里漏写 = 车直着开过去然后停住。
 *      丁字口 / 停车口 : 写一行 MS_CROSS, 【方向写死】:
 *                          arg =  0 : 直行穿过 (盲走到线回阵列正中)
 *                          arg = +1 : 右拐 90        arg = -1 : 左拐 90
 *                        ★ 正撞丁字口时左右两支一模一样, 传感器判不准 -> 必须写死。
 *                        ★ 每个口单独占一行; 走完这一步才继续下一步。
 *      180 度掉头      : 写一行 { MS_TURN, +180, MS_EX_TURN, ... } -> 原地直接转, 不前移。
 *      90 度定角转     : { MS_TURN, ±90, ... } -> 统一转弯序列 (前移+转+找线)。
 *
 * 5) 一个房间 = 连着的 4 行; 2/3/4 号房间照抄房间 1 这组, 只改 room 号和名字:
 *      行1 MS_TRACK  MS_EX_ROOM   循迹到房间口 (大面积黑)
 *      行2 MS_WORK   MS_EX_TIME   停车做事: room = N, exit_arg = 1500ms (测温/LCD/LORA 挂这里)
 *      行3 MS_TURN   +180         原地掉头 (测完原样转回来)
 *      行4 MS_CROSS  -1           退回上一个丁字口, 左拐 90 回主路
 *      ★ 房间口和"回主路撞到的丁字口"在传感器眼里一模一样 (都是大面积黑), 全靠它们在表里的
 *        【位置】区分 -> 这 4 行的顺序不能乱 (行1 是房间口, 行4 才回到路口)。
 *      ★ 表必须"穷尽": 每一个会产生大面积黑的地方都要有一行 —— 表里没写的黑, 车会直接开过去。
 *
 * 6) 每行的两个时间 (最容易混):
 *      stop_ms    = 这一步【做完之后】在原地停多久再进下一步 (属于本行, 不是下一行)
 *      timeout_ms = 兜底: 退出条件一直不成立也往下走, 防卡死
 *                   (180 掉头行用它; 90 度那种走转弯序列的行由 MS_SEQ_MAX_MS 看门狗兜)
 *      收工前那三行 (回充电区 / 停 5s / 回停车场) 照抄表里现成的 CHG / CHG5S / PARK。
 *
 * 7) 填完怎么验 (台架, 别一次跑全表):
 *      把下面的 MISSION_DEBUG_STEPS 改成 1 -> 只跑第 0 行, 验"循迹到第一个岔路口 + 自判方向拐过去";
 *      一段验通了把 N 加 1, 一段一段往下推 (也可以 Keil Misc Controls 加 -DMISSION_DEBUG_STEPS=2)。
 *      每步进出串口都会打一行 (MSTEP n 名字); 屏第 1 行 M<步号><步名><子状态> 看现场卡在第几步。
 *===========================================================================*/
static const MissionStep route[] =
{
/* 动作             arg       退出条件      条件参数   停车ms 超时ms 房间  名字
 * ---------------------------------------------------------------------------
 * ★ 语义全在表里: 传感器只报两种原始事件 —— EV_BLACK (大面积黑) / EV_CORNER (普通弯),
 *   由【当前步的期望】解释; 不符合本步期望的事件一律忽略 (直线上的污渍/光照不会再
 *   演化成假房间/假转弯)。
 * ★ 方向一律写死, 不靠传感器判 (实测传感器的侧向在口子上不可靠)。
 *   MS_CROSS  : 循迹接近 -> 大面积黑 = 到口子 -> arg = 0 直行穿过 / +1 右拐 90 / -1 左拐 90
 *   MS_CORNER : 循迹接近 -> 线拐走了   = 到弯   -> arg = +1 右拐 90 / -1 左拐 90
 *   MS_TRACK  : 纯循迹; 退出条件按表 (ROOM = 到大面积黑)
 *   MS_TURN   : 定角转, 只用于 180 掉头 (不前移, 直接原地转)
 * ★ 表必须"穷尽": 每个大面积黑 / 普通弯都要有一行 —— 表里没写的, 车会直着开过去(或停住)。
 * 左右以【小车视角】为准 (+1 = 右, -1 = 左)。
 * ------------------------------------------------------------------------- */
/* -- 出发: 左腿上 1m -> 充电区丁字口, 直行穿过 --------------------------- */
  { MS_CROSS,        0,   MS_EX_NONE,       0,      400,  12000,  0,  "J1"   },
/* -- 继续上 3m -> 左上角直角弯(右拐) -> 右上角丁字口 ---------------------- */
  { MS_CORNER,      +1,   MS_EX_NONE,       0,      200,  12000,  0,  "C1"   },
  { MS_CROSS,        0,   MS_EX_NONE,       0,      400,  12000,  0,  "J2"   },
/* -- 直行 = 进 1 号房间 --------------------------------------------------- */
  { MS_TRACK,        0,   MS_EX_ROOM,       0,      400,  12000,  0,  "T1"   },
  { MS_WORK,         0,   MS_EX_TIME, MS_WORK_ROOM_MS, 200,   8000,  1,  "WORK1"},
/* -- 掉头 -> 退回右上角丁字口, 左拐 90 下右腿 ----------------------------- */
  { MS_TURN,      +180,   MS_EX_TURN,       0,      200,   9000,  0,  "U180" },
  { MS_CROSS,       -1,   MS_EX_NONE,       0,      400,  12000,  0,  "R1"   },
/* -- 右腿 1m -> 2 号房间丁字口, 左拐进支线 ------------------------------- */
  { MS_CROSS,       -1,   MS_EX_NONE,       0,      400,  12000,  0,  "J3"   },
  { MS_TRACK,        0,   MS_EX_ROOM,       0,      400,  12000,  0,  "T2"   },
  { MS_WORK,         0,   MS_EX_TIME, MS_WORK_ROOM_MS, 200,   8000,  2,  "WORK2"},
  { MS_TURN,      +180,   MS_EX_TURN,       0,      200,   9000,  0,  "U180" },
  { MS_CROSS,       -1,   MS_EX_NONE,       0,      400,  12000,  0,  "R2"   },
/* -- 右腿 1m -> 3 号房间丁字口, 左拐进支线 ------------------------------- */
  { MS_CROSS,       -1,   MS_EX_NONE,       0,      400,  12000,  0,  "J4"   },
  { MS_TRACK,        0,   MS_EX_ROOM,       0,      400,  12000,  0,  "T3"   },
  { MS_WORK,         0,   MS_EX_TIME, MS_WORK_ROOM_MS, 200,   8000,  3,  "WORK3"},
  { MS_TURN,      +180,   MS_EX_TURN,       0,      200,   9000,  0,  "U180" },
  { MS_CROSS,       -1,   MS_EX_NONE,       0,      400,  12000,  0,  "R3"   },
/* -- 右腿到底 -> 左拐进 4 号房间 -> 循迹到房间口 -------------------------- */
  { MS_CORNER,      -1,   MS_EX_NONE,       0,      200,  12000,  0,  "C4"   },
  { MS_TRACK,        0,   MS_EX_ROOM,       0,      400,  12000,  0,  "T4"   },
  { MS_WORK,         0,   MS_EX_TIME, MS_WORK_ROOM_MS, 200,   8000,  4,  "WORK4"},
/* -- 掉头 -> 出 4 号房间, 右拐 90 回右腿 --------------------------------- */
  { MS_TURN,      +180,   MS_EX_TURN,       0,      200,   9000,  0,  "U180" },
  { MS_CORNER,      +1,   MS_EX_NONE,       0,      200,  12000,  0,  "C5"   },
/* -- 沿右腿北上: 3 号口 / 2 号口 都直行穿过 ------------------------------- */
  { MS_CROSS,        0,   MS_EX_NONE,       0,      400,  12000,  0,  "J5"   },
  { MS_CROSS,        0,   MS_EX_NONE,       0,      400,  12000,  0,  "J6"   },
/* -- 右上角丁字口: 左拐 90 上顶边 ---------------------------------------- */
  { MS_CROSS,       -1,   MS_EX_NONE,       0,      400,  12000,  0,  "L90"  },
/* -- 顶边 3m -> 左上角直角弯(左拐) -> 左腿下 3m -> 充电区丁字口(左拐) --- */
  { MS_CORNER,      -1,   MS_EX_NONE,       0,      200,  15000,  0,  "C6"   },
  { MS_CROSS,       -1,   MS_EX_NONE,       0,      400,  15000,  0,  "J7"   },
/* -- 支线里右拐 90 下到充电区 -> 循迹到口 -> 停 5 秒 ---------------------- */
  { MS_CORNER,      +1,   MS_EX_NONE,       0,      200,  12000,  0,  "C7"   },
  { MS_TRACK,        0,   MS_EX_ROOM,       0,      400,  12000,  0,  "CHG"  },
  { MS_WAIT,         0,   MS_EX_TIME,    5000,      300,   8000,  0,  "CHG5S"},
/* -- 掉头 -> 出支线左拐 90 -> 回左腿左拐 90 下到停车场 -------------------- */
  { MS_TURN,      +180,   MS_EX_TURN,       0,      200,   9000,  0,  "U180" },
  { MS_CORNER,      -1,   MS_EX_NONE,       0,      200,  12000,  0,  "C8"   },
  { MS_CROSS,       -1,   MS_EX_NONE,       0,      400,  12000,  0,  "M90"  },
  { MS_TRACK,        0,   MS_EX_ROOM,       0,      400,  12000,  0,  "PARK" },
/* -- 收工 --------------------------------------------------------------- */
  { MS_END,          0,   MS_EX_NONE,       0,        0,      0,  0,  "END"  },
};

#define ROUTE_N_ALL  ((int)(sizeof(route) / sizeof(route[0])))

/* ---- 台架分段调试开关 (不动上面的表就能一段一段验) ----------------------
 * 0    = 跑完整张表 (35 行)
 * N>0  = 只跑表里前 N 行 (第 0 行 ~ 第 N-1 行), 之后收工停车。对照上面 route[] 的行号:
 *          1 = J1 直穿      2 = +C1 左上角右拐   3 = +J2 直穿(进 1 号房间)
 *          4 = +T1          5 = +WORK1           6 = +U180            7 = +R1 退出口左拐
 *          7 = 1 号房间整组走完 | 12 = 2 号房间 | 17 = 3 号房间 | 22 = 4 号房间
 *         25 = 回程两个口 + 右上角左拐 (J5/J6/L90)
 *         30 = 充电区支线 + 停 5s (C6/J7/C7/CHG/CHG5S) | 35 = 收工 (整表)
 *        每验通一段把 N 加 1; 也可以用 Keil Misc Controls 加 -DMISSION_DEBUG_STEPS=2 */
#ifndef MISSION_DEBUG_STEPS
#define MISSION_DEBUG_STEPS   0      /* ★ 0 = 跑【整张表】(35 行, 一路到停车场收工)
                                      *   N>0 = 只跑前 N 行 (一段段验的时候用, 见上面那张对照表)
                                      *   还想分段验就把 0 改回 7/12/17/22/25/30 之一 */
#endif
#define ROUTE_N   (((MISSION_DEBUG_STEPS) > 0 && (MISSION_DEBUG_STEPS) < ROUTE_N_ALL) \
                   ? (MISSION_DEBUG_STEPS) : ROUTE_N_ALL)

#define SUB_RUN   0
#define SUB_STOP  1
#define SUB_DONE  2

static int      ms_active       = 0;
static int      ms_step         = 0;
static uint8_t  ms_sub          = SUB_DONE;
static uint32_t ms_sub_t0       = 0;    /* 本子状态(停车段)开始时刻 */
static uint32_t ms_step_t0      = 0;    /* 本步开始时刻 (计时/超时用) */
static uint8_t  ms_turn_started = 0;    /* 本步的 IMU 转向已启动 */
static uint8_t  ms_work_entered = 0;    /* 本步的 MS_WORK 钩子已调过 */
static char     ms_status[24];
static uint32_t ms_run_t0       = 0;    /* 整套任务开始时刻 */
static uint32_t ms_elapsed_ms   = 0;    /* 任务结束时的总耗时 */

/* ---- 路口/转弯 (2026-10-06) ---- */
static uint8_t  ms_auto_turn        = 0;   /* 普通弯: 正在"前移+原地转" (转完回到本步继续) */
static uint8_t  ms_turn_seq_on      = 0;   /* MS_TURN 步: 正在跑统一转弯序列 (前移+转+找线) */
static uint8_t  ms_cross_phase      = 0;   /* MS_CROSS 相位: 0=循迹等到口子 1=前移+转 2=盲走穿口 */
static uint32_t ms_cross_t0         = 0;   /* 盲走穿口起点 */
static uint8_t  ms_thru_ok          = 0;   /* 盲走穿口里"线回到中间"的连续帧数 */
static uint8_t  ms_busy             = 0;   /* 本拍动作没做完(自动转弯/前移中) -> 别判退出条件 */

static uint8_t  ms_fail      = 0;      /* 0=正常 1=找线失败(NOLINE) 2=转弯序列超时/起不来(TURN fail) */

/*---------------------------------------------------------------------------
 * 弱钩子: 默认空实现; 在 empty.c 里同名再写一遍就覆盖了 (不用改本文件)
 *-------------------------------------------------------------------------*/
__attribute__((weak)) void Mission_OnWork(int room)      { (void)room; }
__attribute__((weak)) void Mission_OnWorkTick(int room, uint32_t elapsed_ms) { (void)room; (void)elapsed_ms; }
__attribute__((weak)) void Mission_OnStepEnter(int step) { (void)step; }
__attribute__((weak)) void Mission_OnDone(void)          { }

/*---------------------------------------------------------------------------
 * 内部
 *-------------------------------------------------------------------------*/
static void ms_sync_now(uint32_t now)
{
    ms_sub_t0  = now;
    ms_step_t0 = now;
}

static void ms_finish(void)
{
    if (ms_active)
    {
        ms_elapsed_ms = Get_Time() - ms_run_t0;
    }
    ms_active = 0;
    ms_sub    = SUB_DONE;
    Track_Stop();
    Track_Detect(1);                /* * 收工/急停: 保证检测是打开的 (转向中途按 S2 也不会把判定关死) */
    Mission_OnDone();
}

/* 转弯序列被判死/IMU 起不来时的统一收工: 停车 + 标记 + 任务结束 (屏显 TURN fail) */
static void ms_fail_seq(void)
{
    ms_fail  = 2;
    ms_finish();
}

/* 进入"步间停车" */
static void ms_enter_stop(uint32_t now)
{
    ms_sub    = SUB_STOP;
    ms_sub_t0 = now;
    Track_Stop();

    /* [A] 步间停车 = 刚做完一个动作(多半是转弯): 检测重新打开 + 再屏蔽 TRACK_SUPPRESS_MS。
     *     原因: 这时车多半还在路口边上/线在阵列边缘, 立刻判会判出假岔路 -> 连转 (用户实测)。 */
    Track_Detect(1);
    Track_Suppress(TRACK_SUPPRESS_MS);
}

/* 进入下一步 */
static void ms_next_step(uint32_t now)
{
    ms_step++;
    if (ms_step >= ROUTE_N) { ms_finish(); return; }

    ms_sub          = SUB_RUN;
    ms_turn_started = 0;
    ms_work_entered = 0;
    ms_cross_phase  = 0;             /* 岔路口相位 每步都从头开始 */
    ms_thru_ok      = 0;

    /* 停车期间(车没动)攒下的事件丢掉, 否则下一步一进 RUN 就立刻误触发 */
    (void)Track_TakeCross();
    (void)Track_TakeRoom();
    (void)Track_TakeBranch();
    (void)Track_TakeCorner();

    ms_sync_now(now);
    Mission_OnStepEnter(ms_step);
}

/* 退出条件成立? (每拍在 SUB_RUN 里问一次) */
static int ms_exit_met(const MissionStep *s, uint32_t now)
{
    switch (s->exit)
    {
    case MS_EX_CROSS: return Track_TakeCross();
    case MS_EX_ROOM:  return Track_TakeRoom();
    case MS_EX_JUNC:  return Track_TakeRoom();   /* 到 T 字口/主线路口: 判据同"大面积黑" */
    case MS_EX_TIME:  return ((now - ms_step_t0) >= (uint32_t)s->exit_arg);
    case MS_EX_TURN:  return (ms_turn_started && !ImuTurn_IsBusy());
    case MS_EX_LINE:  return (((~track_bits) & (uint8_t)s->exit_arg) != 0);  /* 掩码里任一路压线 */
    default:          return 0;
    }
}

/*---------------------------------------------------------------------------
 * 对外接口
 *-------------------------------------------------------------------------*/
void Mission_Init(void)
{
    ms_active           = 0;
    ms_step             = 0;
    ms_sub              = SUB_DONE;
    ms_turn_started     = 0;
    ms_work_entered     = 0;
    ms_auto_turn        = 0;
    ms_turn_seq_on      = 0;
    ms_cross_phase      = 0;
    ms_thru_ok          = 0;
    ms_busy             = 0;
    ms_fail             = 0;
    ms_sync_now(Get_Time());
    ms_run_t0            = Get_Time();
    ms_elapsed_ms        = 0;
    Corner_Init();
    Track_Detect(1);                /* 上电保证判定是打开的 */
}

void Mission_Start(void)
{
    ms_active           = 1;
    ms_step             = 0;
    ms_sub              = SUB_RUN;
    ms_turn_started     = 0;
    ms_work_entered     = 0;
    ms_auto_turn        = 0;
    ms_turn_seq_on      = 0;
    ms_cross_phase      = 0;
    ms_thru_ok          = 0;
    ms_busy             = 0;
    ms_fail             = 0;
    ms_sync_now(Get_Time());
    ms_run_t0            = Get_Time();
    ms_elapsed_ms        = 0;
    Corner_Init();
    Track_Detect(1);                /* 打开岔路/普通弯判定 */
    Track_Suppress(MS_START_GUARD_MS);  /* 起步保护: 先离开停车线, 再开始认事件 */
    Track_Reset();                  /* 清循迹的丢线计时/PD 历史 (+ XunJi 里清路口/岔路事件) */
    Mission_OnStepEnter(0);
}

void Mission_Stop(void)
{
    Corner_Abort();
    ImuTurn_Stop();                 /* 转向中就先停它 */
    ms_finish();
}

int Mission_IsActive(void) { return ms_active; }
int Mission_GetStep(void)  { return ms_step; }
char Mission_GetSub(void)
{
    if (!ms_active)             return 'D';
    if (ms_sub == SUB_STOP)     return 'S';
    if (Corner_IsBusy())
    {
        int ph = Corner_GetPhase();
        if (ph == CORNER_PHASE_ARC)     return 'A';
        if (ph == CORNER_PHASE_BLEND)   return 'B';
        if (ph == CORNER_PHASE_FIND)    return 'F';
        if (ph == CORNER_PHASE_CAPTURE) return 'C';
    }
    if (ImuTurn_IsBusy())       return 'T';
    return 'R';
}

int Mission_GetFail(void) { return ms_fail; }   /* 1 = 上一次任务因为找不到线停了 (屏显 NOLINE) */
uint32_t Mission_GetElapsedMs(void)
{
    return ms_active ? (Get_Time() - ms_run_t0) : ms_elapsed_ms;
}

const char *Mission_GetStepName(void)
{
    if (ms_step >= ROUTE_N) return "----";
    return route[ms_step].name;
}

const char *Mission_GetStatus(void)
{
    if (!ms_active) { sprintf(ms_status, "IDLE"); return ms_status; }
    sprintf(ms_status, "M%02d %-4s %c", ms_step, Mission_GetStepName(), Mission_GetSub());
    return ms_status;
}

int Mission_GetCrossCnt(void) { return track_cross_cnt; }

/*---------------------------------------------------------------------------
 * 5ms 推进
 *-------------------------------------------------------------------------*/
/* "线回到阵列中间" —— 盲走穿口结束时机的判据: 压线路数少, 且都落在中心那几路 */
static int line_is_clean(void)
{
    uint32_t black = (uint32_t)(~track_bits) & 0xFFu;

    if ((track_nblack < 1) || (track_nblack > MS_THRU_MAX_BLACK)) return 0;
    if ((black & ~(uint32_t)CORNER_CENTER_MASK) != 0)             return 0;
    return 1;
}

/*---------------------------------------------------------------------------
 * 循迹一拍 —— MS_TRACK / MS_CROSS / MS_CORNER 的"循迹段"共用
 *   ★ 这里【不】处理普通弯: 普通弯在路线表里单独占一行 (MS_CORNER, 方向写死)。
 *     这样循迹段只做一件事 —— 跟着线走 —— 不会被传感器的侧向判定带偏
 *     (上一版就是在这里"自动转普通弯", 结果在充电区丁字口自己拐了 90 度)。
 *---------------------------------------------------------------------------*/
static void ms_do_track(void)
{
    Track_Run();
}

void Mission_Run(void)
{
    const MissionStep *s;
    uint32_t now;

    if (!ms_active) return;

    now = Get_Time();
    s   = &route[ms_step];

    /* ---- 收工步 ---- */
    if (s->act == MS_END) { ms_finish(); return; }

    switch (ms_sub)
    {
    /* ================= 执行本步 ================= */
    case SUB_RUN:
        ms_busy = 0;

        /* 兜底超时: 条件一直不成立也往下走, 防止卡死在一步
         * (自动转弯/前移中不判超时, 否则一转就 500ms+ 会被误判) */
        if (!ms_auto_turn && (ms_cross_phase == 0) &&
            (s->timeout_ms > 0) && ((now - ms_step_t0) > (uint32_t)s->timeout_ms))
        {
            ms_enter_stop(now);
            return;
        }

        switch (s->act)
        {
        case MS_TRACK:
            ms_do_track();                                /* 循迹 (普通弯请单独写一行 MS_CORNER) */
            break;

        case MS_CROSS:                                    /* 到口子/停车线: 循迹接近 -> 大面积黑 -> 按 arg 走 */
            if (ms_cross_phase == 0)                      /* ① 循迹接近 (途中遇到普通弯自己转) */
            {
                ms_do_track();
                if (Track_TakeRoom() || Track_TakeBranch())  /* 大面积黑 / 旁边岔出支线 = 到口子 */
                {
                    if (s->arg == 0)                      /* arg=0: 直行穿过 */
                    {
                        ms_cross_phase = 2;
                        ms_cross_t0    = now;
                        ms_thru_ok     = 0;
                    }
                    else                                  /* arg=±1: 连续圆弧转 90 (方向写死在表里) */
                    {
                        if (Corner_Start((s->arg > 0) ? +1 : -1, 90,
                                         Track_GetBaseSpeed()) == 0)
                        {
                            ms_cross_phase = 1;
                            ms_auto_turn   = 1;
                            Track_Reset();
                        }
                        else
                        {
                            ms_fail = 2;
                            ms_finish();
                            return;
                        }
                    }
                }
            }
            else if (ms_cross_phase == 1)                 /* ② 连续圆弧 + 主动找线 */
            {
                ms_busy = 1;
                Corner_Update();
                if (!Corner_IsBusy())
                {
                    if (Corner_GetFail() != CORNER_FAIL_NONE)
                    {
                        ms_fail = 2;
                        ms_finish();
                        return;
                    }
                    ms_cross_phase = 0;
                    ms_auto_turn   = 0;
                    Track_Reset();
                    Corner_Init();
                    ms_next_step(now);
                    return;
                }
            }
            else                                          /* ③ 盲走穿口: 直走, 直到线回到阵列中间 (或超时) */
            {
                ms_busy = 1;

                if ((now - ms_cross_t0) >= (uint32_t)MS_THRU_MIN_MS)
                {
                    Track_ReadOnce();
                    if (line_is_clean()) { if (ms_thru_ok < 250) ms_thru_ok++; }
                    else                 { ms_thru_ok = 0; }
                }

                if ((((now - ms_cross_t0) >= (uint32_t)MS_THRU_MIN_MS) && (ms_thru_ok >= 2)) ||
                    ((now - ms_cross_t0) >= (uint32_t)MS_THRU_MAX_MS))
                {
                    ms_cross_phase = 0;
                    ms_auto_turn   = 0;
                    Track_Reset();
                    ms_next_step(now);
                    return;
                }
                Motor_SetLeftPWM(MS_BLIND_SPEED);
                Motor_SetRightPWM(MS_BLIND_SPEED);
            }
            break;

        case MS_CORNER:                                   /* 普通弯: 线拐走了 -> 按表中 arg 转 90 */
            if (!ms_turn_seq_on)
            {
                ms_do_track();
                if (Track_TakeCorner())                   /* 线从阵列侧面整段离开 = 到弯了 */
                {
                    if (Corner_Start((s->arg > 0) ? +1 : -1, 90,
                                     Track_GetBaseSpeed()) != 0)
                    {
                        ms_fail = 2;
                        ms_finish();
                        return;
                    }
                    ms_turn_started = 1;
                    ms_turn_seq_on  = 1;
                    ms_auto_turn    = 1;                  /* 序列进行中: 本步不判超时/退出条件 */
                    Track_Reset();
                }
            }
            else                                          /* 转弯序列: 连续圆弧 + 主动找线 */
            {
                ms_busy = 1;
                Corner_Update();
                if (!Corner_IsBusy())
                {
                    if (Corner_GetFail() != CORNER_FAIL_NONE)
                    {
                        ms_fail = 2;
                        ms_finish();
                        return;
                    }
                    ms_turn_seq_on = 0;
                    ms_auto_turn   = 0;
                    Track_Detect(1);
                    Track_Suppress(TRACK_SUPPRESS_MS);
                    Track_Reset();
                    Corner_Init();
                    if (ms_active) ms_next_step(now);
                }
            }
            break;

        case MS_BLIND:                                    /* 盲走直行: 不看线 */
            {
                int p = (s->arg > 0) ? (int)s->arg : MS_BLIND_SPEED;
                Motor_SetLeftPWM(p);
                Motor_SetRightPWM(p);
            }
            break;

        case MS_TURN:                                     /* 连续定角转弯: arg = ±90 / ±180 */
            if (!ms_turn_seq_on)
            {
                int dir = (s->arg >= 0) ? +1 : -1;
                int deg = (s->arg >= 0) ? (int)s->arg : -(int)s->arg;

                if (Corner_Start(dir, deg, Track_GetBaseSpeed()) != 0)
                {
                    ms_fail = 2;
                    ms_finish();
                    return;
                }
                ms_turn_started = 1;
                ms_turn_seq_on  = 1;
                ms_auto_turn    = 1;
                Track_Reset();
                return;
            }

            ms_busy = 1;
            Corner_Update();
            if (!Corner_IsBusy())
            {
                if (Corner_GetFail() != CORNER_FAIL_NONE)
                {
                    ms_fail = 2;
                    ms_finish();
                    return;
                }
                ms_turn_seq_on = 0;
                ms_auto_turn   = 0;
                Track_Detect(1);
                Track_Suppress(TRACK_SUPPRESS_MS);
                Track_Reset();
                Corner_Init();
                if (ms_active) ms_next_step(now);
            }
            return;

        case MS_WAIT:
            Track_Stop();
            break;

        case MS_WORK:                                     /* 工作环节: 停车 + 钩子 */
            Track_Stop();
            if (!ms_work_entered)
            {
                ms_work_entered = 1;
                ms_step_t0      = now;                    /* 工作计时从这里开始 */
                Mission_OnWork((int)s->room);
            }
            /* 每拍再回调一次: 让"播报 -> 等 N 秒 -> 测温 -> 报完成"能写成非阻塞状态机,
             * 不用在钩子里死等 (死等会把协作式调度连同急停一起卡住) */
            Mission_OnWorkTick((int)s->room, (uint32_t)(now - ms_step_t0));
            break;

        default:
            Track_Stop();
            break;
        }

        /* ---- 退出条件 ---- */
        if (!ms_busy && ms_exit_met(s, now)) ms_enter_stop(now);   /* 自动转弯/前移中不判 */
        return;

    /* ================= 步间停车 (以后插功能的地方) ================= */
    case SUB_STOP:
        Track_Stop();
        if (s->stop_ms == 0 || (now - ms_sub_t0) >= (uint32_t)s->stop_ms) ms_next_step(now);
        return;

    default:
        return;
    }
}
