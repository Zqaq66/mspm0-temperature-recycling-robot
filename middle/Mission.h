#ifndef __MISSION_H
#define __MISSION_H

#include "ti_msp_dl_config.h"
#include "stdint.h"

/*===========================================================================
 * Mission: route table + non-blocking orchestration.
 * Normal motion: TRACK -> CornerCtrl arc -> line acquisition -> TRACK.
 * CornerCtrl uses IMU heading, normalized differential, and gray-line feedback.
 * Only WORK/WAIT/end/fault intentionally stop. Route semantics stay in route[].
 *===========================================================================*/

/* ---------------- 动作 ---------------- */
#define MS_TRACK     0   /* 循迹前进 (调 Track_Run) */
#define MS_BLIND     1   /* 盲走直行: 定 PWM 直走, 不看线 (穿过路口/驶入房间用) */
#define MS_TURN      2   /* 连续 IMU 定角转弯: arg = ±90 / ±180
                          *   外轮前进、内轮低速，不使用固定前移时间。
                          *   到角后仍未捕获线时由 CornerCtrl 继续低速找线。 */
#define MS_WAIT      3   /* 停车等待: arg = 毫秒 */
#define MS_WORK      4   /* 工作环节: 停车 + 调 Mission_OnWork() + 等 arg 毫秒 */
#define MS_END       5   /* 收工: 停车, 任务结束 */
#define MS_CROSS     6   /* 到口子/停车线: 循迹接近 -> 大面积黑 -> 按 arg 处理
                          *   arg =  0 = 直行穿过并恢复中心线
                          *   arg = +1 = 连续圆弧右转 90  arg = -1 = 左转 90
                          *   方向由路线表写死，传感器只报原始事件。 */
#define MS_CORNER    7   /* 普通直角弯: 线从阵列侧面离开 -> 连续圆弧转弯
                          *   arg = +1 = 右转 90  arg = -1 = 左转 90
                          *   不单独前移，不主动停车，转后进入找线/软接管。 */

/* ---------------- 退出条件 ---------------- */
#define MS_EX_NONE   0   /* 不会自己退出 (靠 timeout_ms / 只做动作) */
#define MS_EX_CROSS  1   /* 检测到路口 (最左/最右压线) —— 边沿式, 不会连触 */
#define MS_EX_ROOM   2   /* 检测到房间/工作区黑块 (大面积压线) */
#define MS_EX_TIME   3   /* 计时到 exit_arg 毫秒 */
#define MS_EX_TURN   4   /* IMU 转向完成 */
#define MS_EX_JUNC   6   /* 到 T 字口/主线路口 (和 MS_EX_ROOM 同一个判据: 大面积黑),
                          * 名字更贴切, 给"从房间支线回到主路"那一步用 */
#define MS_EX_LINE   5   /* 指定通道重新压线: exit_arg = 位掩码 (bit=0 表示压线),
                          * 例: 0xC0 = bit6/bit7 (车右侧的线), 0x03 = bit0/bit1 (左侧) */

/* ---------------- 步骤 ---------------- */
typedef struct
{
    uint8_t  act;         /* MS_* 动作 */
    int16_t  arg;         /* TURN: 角度 | BLIND: PWM(0=默认) | WAIT/WORK: 毫秒 */
    uint8_t  exit;        /* MS_EX_* 退出条件 */
    int16_t  exit_arg;    /* TIME: 毫秒 | LINE: 位掩码 */
    uint16_t stop_ms;     /* 退出后先停车这么多毫秒 (步间停车, 0 = 不停直接进下一步) */
    uint16_t timeout_ms;  /* 本步兜底超时 (0 = 不限); 超时也往下走, 防止卡死 */
    uint8_t  room;        /* WORK 步: 房间号 (0 = 不是房间) */
    const char *name;     /* 短名 (<=4 字符, 屏显/串口用) */
} MissionStep;

void Mission_Init(void);
void Mission_Start(void);              /* 启动任务 (回到第 0 步) */
void Mission_Stop(void);               /* 放弃/急停 */
void Mission_Run(void);                /* 5ms 任务里调 */
int  Mission_IsActive(void);           /* 1 = 任务在跑 */
int  Mission_GetStep(void);            /* 当前步号 */
const char *Mission_GetStepName(void); /* 当前步名 */
char Mission_GetSub(void);             /* 'R'跑 / 'S'停 / 'W'工作 / 'D'完成 */
const char *Mission_GetStatus(void);   /* "M03 R90 S" 这种一行状态 (串口/屏显) */
int  Mission_GetCrossCnt(void);        /* 路上一共遇到几个路口 (调试) */
int  Mission_GetFail(void);            /* 1 = 上一次任务因为【转完找不到线】停了 (屏显 NOLINE) */
uint32_t Mission_GetElapsedMs(void);   /* 本次任务已运行/最近一次总耗时 (ms) */
/* ---------------- 弱钩子 (在 empty.c 里覆盖即可, 这里是空实现) ----------------
 * ★ 别在里面长时间阻塞 (5ms 任务里): 要等就靠 MS_WORK 步的 arg 毫秒 */
void Mission_OnWork(int room);         /* 到房间/工作区的工作环节 (测温/语音/LCD/LORA) */
void Mission_OnWorkTick(int room, uint32_t elapsed_ms); /* 同上, 但每拍(5ms)调一次: 把工作环节写成非阻塞定时流程 */
void Mission_OnStepEnter(int step);    /* 每一步开始时 (打串口日志用) */
void Mission_OnDone(void);             /* 任务全部完成 */

#endif
