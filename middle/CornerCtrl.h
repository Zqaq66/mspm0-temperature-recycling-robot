#ifndef __CORNER_CTRL_H__
#define __CORNER_CTRL_H__

#include <stdint.h>

/* Non-blocking continuous corner controller. */

#define CORNER_PHASE_IDLE       0
#define CORNER_PHASE_ARC        1
#define CORNER_PHASE_BLEND      2
#define CORNER_PHASE_FIND       3
#define CORNER_PHASE_CAPTURE    4
#define CORNER_PHASE_DONE       5
#define CORNER_PHASE_FAIL       6

#define CORNER_FAIL_NONE        0
#define CORNER_FAIL_IMU         1
#define CORNER_FAIL_TIMEOUT     2
#define CORNER_FAIL_LINE        3

void Corner_Init(void);
int  Corner_Start(int dir, int target_deg, int base_speed);
void Corner_Update(void);
void Corner_Abort(void);

int  Corner_IsBusy(void);
int  Corner_GetPhase(void);
int  Corner_GetFail(void);
int  Corner_GetYaw(void);
int  Corner_GetRemainingDeg(void);
int  Corner_GetLastLinePos(void);
int  Corner_GetSearchStep(void);

#endif
