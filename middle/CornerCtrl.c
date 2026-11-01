#include "CornerCtrl.h"

#include "XunJi.h"
#include "Motor.h"
#include "Timer.h"
#include "imu_uart_driver.h"
#include "ImuTurn.h"

#define CC_IMU_OFF_MS          300U
#define CC_ARC_TIMEOUT_MS      5000U
#define CC_FIND_TIMEOUT_MS     2200U
#define CC_BLEND_TIMEOUT_MS     600U
#define CC_CAPTURE_TIMEOUT_MS   1000U

#define CC_LINE_START_DEG       45.0f
#define CC_LINE_READY_DEG       68.0f
#define CC_TARGET_TOL_DEG        5.0f
#define CC_TARGET_FAST_DEG       8.0f

#define CC_KP                   2.2f
#define CC_KD                   0.90f
#define CC_HEAD_KP              2.0f
#define CC_HEAD_KD              0.70f
#define CC_LINE_KP              1.20f
#define CC_DIFF_SLEW             36

/*
 * Measured chassis: b=200 mm, d=150 mm, sensor span W=70 mm.
 * Outer/inner = 5 gives curve ratio 2/3 and a nominal radius of 150 mm.
 */
#define CC_TURN_OUTER_PCT        130
#define CC_TURN_INNER_PCT         26
#define CC_FIND_SPEED            155
#define CC_FIND_AMP_STEP          8
#define CC_FIND_MAX_AMP           32
#define CC_FIND_LEG_MS           220U
#define CC_FIND_STEPS              8

#define CC_CAPTURE_SPEED         175
#define CC_LINE_CONFIRM_FRAMES     5
#define CC_LINE_LOST_MS          140U

static uint8_t  cc_phase       = CORNER_PHASE_IDLE;
static uint8_t  cc_fail_code   = CORNER_FAIL_NONE;
static int8_t   cc_dir         = 1;
static int      cc_base_speed  = 250;
static float    cc_target_rel  = 0.0f;
static float    cc_rel_yaw     = 0.0f;
static float    cc_last_raw_yaw = 0.0f;
static float    cc_yaw         = 0.0f;
static float    cc_rate        = 0.0f;
static float    cc_last_yaw    = 0.0f;
static uint32_t cc_last_sample_ms = 0U;
static uint32_t cc_last_rx_ms  = 0U;
static uint32_t cc_last_rx_count = 0U;
static uint32_t cc_t0          = 0U;
static uint32_t cc_state_t0    = 0U;
static int      cc_diff        = 0;
static int      cc_line_pos    = -1;
static int      cc_last_line_pos = 350;
static int      cc_line_confirm = 0;
static int8_t   cc_last_line_side = 0;
static uint32_t cc_line_seen_ms = 0U;

static int      cc_find_step   = 0;
static int8_t   cc_find_dir    = 1;
static int      cc_find_amp    = CC_FIND_AMP_STEP;
static uint32_t cc_find_leg_t0 = 0U;

static float cc_norm180(float a)
{
    while (a > 180.0f)  a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static float cc_dir_delta(float d)
{
    d = cc_norm180(d);
    if ((cc_dir > 0) && (d == -180.0f)) d =  180.0f;
    if ((cc_dir < 0) && (d ==  180.0f)) d = -180.0f;
    return d;
}

static float cc_abs(float a)
{
    return (a >= 0.0f) ? a : -a;
}

static int cc_clamp(int x, int lo, int hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static int cc_iabs(int x)
{
    return (x >= 0) ? x : -x;
}

static int cc_round(float x)
{
    return (int)((x >= 0.0f) ? (x + 0.5f) : (x - 0.5f));
}

static int cc_imu_read(float *yaw, float *rate)
{
    float euler[3];
    uint32_t now;
    uint32_t rx;

    if (IMU_GetEuler(euler) != 0) return -1;

    now = Get_Time();
    rx  = IMU_GetRxByteCount();
    if (rx != cc_last_rx_count)
    {
        cc_last_rx_count = rx;
        cc_last_rx_ms = now;
    }
    if ((now - cc_last_rx_ms) > CC_IMU_OFF_MS) return -1;

    *yaw = cc_norm180(euler[2] * (float)IMU_TURN_YAW_SIGN);
    if (*yaw != cc_last_yaw)
    {
        uint32_t dt = now - cc_last_sample_ms;
        if (dt < 5U) dt = 5U;
        if (dt > 100U) dt = 100U;
        *rate = cc_norm180(*yaw - cc_last_yaw) * 1000.0f / (float)dt;
        cc_rate += (*rate - cc_rate) * 0.35f;
        cc_last_yaw = *yaw;
        cc_last_sample_ms = now;
    }
    *rate = cc_rate;
    return 0;
}

static int cc_progress_deg(float yaw)
{
    (void)yaw;
    return cc_round(cc_rel_yaw);
}

static int cc_remaining_deg(float yaw)
{
    (void)yaw;
    return cc_round(cc_target_rel - cc_rel_yaw);
}

static int cc_common_speed(void)
{
    int outer = (cc_base_speed * CC_TURN_OUTER_PCT) / 100;
    int inner = (cc_base_speed * CC_TURN_INNER_PCT) / 100;
    int common;

    if (outer > 999) outer = 999;
    if (inner < 40) inner = 40;
    if (inner > outer) inner = outer;
    common = (outer + inner) / 2;
    if (common < 80) common = 80;
    return common;
}

static int cc_diff_limit(int common)
{
    int limit = common - 40;
    if (limit < 20) limit = 20;
    if (limit > 420) limit = 420;
    return limit;
}

static void cc_output(int common, int diff)
{
    int left;
    int right;

    diff = cc_clamp(diff, -cc_diff_limit(common), cc_diff_limit(common));
    left  = cc_clamp(common + diff, 0, 999);
    right = cc_clamp(common - diff, 0, 999);
    Motor_SetLeftPWM(left);
    Motor_SetRightPWM(right);
}

static void cc_fail(int reason)
{
    cc_fail_code = (uint8_t)reason;
    cc_phase = CORNER_PHASE_FAIL;
    Track_Stop();
    Track_Detect(1);
    Track_LineCandidateReset();
}

static void cc_finish(void)
{
    cc_phase = CORNER_PHASE_DONE;
    Track_Detect(1);
    Track_Suppress(180U);
    Track_LineCandidateReset();
}

static void cc_begin_find(uint32_t now)
{
    cc_phase = CORNER_PHASE_FIND;
    cc_state_t0 = now;
    cc_find_step = 0;
    cc_find_amp = CC_FIND_AMP_STEP;
    if (cc_last_line_side < 0)      cc_find_dir = -1;
    else if (cc_last_line_side > 0) cc_find_dir = 1;
    else                            cc_find_dir = cc_dir;
    cc_find_leg_t0 = now;
    cc_line_confirm = 0;
}

static void cc_begin_capture(uint32_t now)
{
    cc_phase = CORNER_PHASE_CAPTURE;
    cc_state_t0 = now;
    cc_line_seen_ms = now;
    cc_line_confirm = 0;
}

static void cc_begin_blend(uint32_t now)
{
    cc_phase = CORNER_PHASE_BLEND;
    cc_state_t0 = now;
    cc_line_seen_ms = now;
    cc_line_confirm = 0;
}

static void cc_update_line(TrackLineCandidate *lc)
{
    int progress;

    Track_ReadOnce();
    Track_LineCandidateUpdate(lc);
    progress = cc_progress_deg(cc_yaw);
    if (lc->valid && ((cc_phase != CORNER_PHASE_ARC) ||
                       (progress >= (int)CC_LINE_START_DEG)))
    {
        cc_line_pos = lc->pos;
        cc_last_line_pos = lc->pos;
        cc_last_line_side = lc->side;
        cc_line_seen_ms = Get_Time();
    }
    else if ((!lc->valid) &&
             ((cc_phase == CORNER_PHASE_CAPTURE) ||
              (cc_phase == CORNER_PHASE_BLEND)))
    {
        cc_line_pos = 350;
    }
}

void Corner_Init(void)
{
    cc_phase = CORNER_PHASE_IDLE;
    cc_fail_code = CORNER_FAIL_NONE;
    cc_diff = 0;
    cc_line_pos = -1;
    cc_last_line_pos = 350;
    cc_line_confirm = 0;
    cc_last_line_side = 0;
    cc_last_yaw = 0.0f;
    cc_rel_yaw = 0.0f;
    cc_last_raw_yaw = 0.0f;
    cc_rate = 0.0f;
    cc_last_sample_ms = Get_Time();
    cc_last_rx_ms = Get_Time();
    cc_last_rx_count = IMU_GetRxByteCount();
}

int Corner_Start(int dir, int target_deg, int base_speed)
{
    float euler[3];
    float yaw;
    uint32_t now;

    if (cc_phase != CORNER_PHASE_IDLE) return -1;
    if ((dir != -1) && (dir != 1)) return -1;
    if (target_deg <= 0) return -1;

    now = Get_Time();
    if (IMU_GetEuler(euler) != 0) return -1;
    cc_last_rx_ms = now;
    cc_last_rx_count = IMU_GetRxByteCount();
    yaw = cc_norm180(euler[2] * (float)IMU_TURN_YAW_SIGN);

    cc_dir = (int8_t)dir;
    cc_base_speed = (base_speed > 0) ? base_speed : 250;
    if (cc_base_speed < TRACK_SPEED_MIN) cc_base_speed = TRACK_SPEED_MIN;
    cc_target_rel = (float)dir * (float)target_deg;
    cc_rel_yaw = 0.0f;
    cc_last_raw_yaw = yaw;
    cc_yaw = yaw;
    cc_last_yaw = yaw;
    cc_last_sample_ms = now;
    cc_rate = 0.0f;
    cc_diff = dir * (cc_common_speed() - (cc_base_speed * CC_TURN_INNER_PCT) / 100);
    cc_line_pos = -1;
    cc_last_line_pos = 350;
    cc_last_line_side = 0;
    cc_line_confirm = 0;
    cc_fail_code = CORNER_FAIL_NONE;
    cc_t0 = now;
    cc_state_t0 = now;
    cc_find_step = 0;
    cc_find_dir = dir;
    cc_find_amp = CC_FIND_AMP_STEP;
    cc_phase = CORNER_PHASE_ARC;

    Track_Detect(0);
    Track_LineCandidateReset();
    Motor_Enable();
    cc_output(cc_common_speed(), cc_diff);
    return 0;
}

void Corner_Update(void)
{
    TrackLineCandidate lc;
    float yaw;
    float rate;
    int remaining;
    int progress;
    int common;
    int diff_limit;
    int diff_cmd;
    uint32_t now;

    if ((cc_phase == CORNER_PHASE_IDLE) ||
        (cc_phase == CORNER_PHASE_DONE) ||
        (cc_phase == CORNER_PHASE_FAIL))
    {
        return;
    }

    if (cc_imu_read(&yaw, &rate) != 0)
    {
        cc_fail(CORNER_FAIL_IMU);
        return;
    }

    cc_rel_yaw += cc_dir_delta(yaw - cc_last_raw_yaw);
    cc_last_raw_yaw = yaw;
    cc_yaw = yaw;
    now = Get_Time();

    if ((cc_phase == CORNER_PHASE_ARC) &&
        ((now - cc_t0) > CC_ARC_TIMEOUT_MS))
    {
        cc_begin_find(now);
        return;
    }

    if ((cc_phase == CORNER_PHASE_FIND) &&
        ((now - cc_state_t0) > CC_FIND_TIMEOUT_MS))
    {
        cc_fail(CORNER_FAIL_LINE);
        return;
    }
    if ((cc_phase == CORNER_PHASE_BLEND) &&
        ((now - cc_state_t0) > CC_BLEND_TIMEOUT_MS))
    {
        cc_begin_find(now);
        return;
    }
    if ((cc_phase == CORNER_PHASE_CAPTURE) &&
        ((now - cc_state_t0) > CC_CAPTURE_TIMEOUT_MS))
    {
        cc_begin_find(now);
        return;
    }

    remaining = cc_remaining_deg(yaw);
    progress = cc_progress_deg(yaw);
    cc_update_line(&lc);
    if (lc.valid) cc_line_pos = lc.pos;

    switch (cc_phase)
    {
    case CORNER_PHASE_ARC:
        common = cc_common_speed();
        diff_limit = cc_diff_limit(common);
        diff_cmd = cc_dir * (common - (cc_base_speed * CC_TURN_INNER_PCT) / 100);
        diff_cmd += cc_round(CC_KP * (float)remaining);
        diff_cmd -= cc_round(CC_KD * rate);
        if ((progress >= (int)CC_LINE_START_DEG) && lc.valid)
        {
            float line_weight = (cc_iabs(remaining) <= 15) ? 1.0f : 0.20f;
            diff_cmd += cc_round(CC_LINE_KP * line_weight *
                                 (float)(lc.pos - 350));
        }
        diff_cmd = cc_clamp(diff_cmd, -diff_limit, diff_limit);
        if (diff_cmd > cc_diff + CC_DIFF_SLEW) diff_cmd = cc_diff + CC_DIFF_SLEW;
        if (diff_cmd < cc_diff - CC_DIFF_SLEW) diff_cmd = cc_diff - CC_DIFF_SLEW;
        cc_diff = diff_cmd;
        cc_output(common, cc_diff);

        if ((progress >= (int)CC_LINE_READY_DEG) && lc.valid &&
            (cc_iabs(remaining) <= 20))
        {
            cc_begin_blend(now);
            return;
        }
        if ((cc_iabs(remaining) <= (int)CC_TARGET_TOL_DEG) &&
            (cc_abs(rate) < 18.0f))
        {
            if (lc.stable && (cc_iabs(remaining) <= (int)CC_TARGET_FAST_DEG))
            {
                cc_finish();
            }
            else
            {
                cc_begin_find(now);
            }
        }
        break;

    case CORNER_PHASE_BLEND:
        common = CC_CAPTURE_SPEED;
        diff_limit = cc_diff_limit(common);
        diff_cmd = cc_round(CC_HEAD_KP *
                            cc_norm180(cc_target_rel - cc_rel_yaw));
        diff_cmd -= cc_round(CC_HEAD_KD * rate);
        if (lc.valid) diff_cmd += cc_round(CC_LINE_KP * (float)(lc.pos - 350));
        diff_cmd = cc_clamp(diff_cmd, -diff_limit, diff_limit);
        cc_diff = diff_cmd;
        cc_output(common, cc_diff);
        if (lc.stable && (cc_iabs(remaining) <= (int)CC_TARGET_FAST_DEG))
        {
            cc_line_confirm++;
            if (cc_line_confirm >= CC_LINE_CONFIRM_FRAMES)
            {
                cc_finish();
            }
        }
        else
        {
            cc_line_confirm = 0;
        }
        if ((now - cc_line_seen_ms) > CC_LINE_LOST_MS)
        {
            cc_begin_find(now);
        }
        break;

    case CORNER_PHASE_FIND:
        common = CC_FIND_SPEED;
        diff_limit = cc_diff_limit(common);
        diff_cmd = cc_round(CC_HEAD_KP *
                            cc_norm180(cc_target_rel +
                                       (float)(cc_find_dir * cc_find_amp) -
                                       cc_rel_yaw));
        diff_cmd -= cc_round(CC_HEAD_KD * rate);
        diff_cmd = cc_clamp(diff_cmd, -diff_limit, diff_limit);
        cc_diff = diff_cmd;
        cc_output(common, cc_diff);
        if (lc.valid)
        {
            cc_begin_capture(now);
            return;
        }
        if ((now - cc_find_leg_t0) >= CC_FIND_LEG_MS)
        {
            cc_find_step++;
            if (cc_find_step >= (2 * CC_FIND_STEPS))
            {
                cc_fail(CORNER_FAIL_LINE);
                return;
            }
            cc_find_dir = ((cc_find_step & 1) != 0) ? -cc_find_dir : cc_find_dir;
            if ((cc_find_step & 1) == 0)
            {
                cc_find_amp += CC_FIND_AMP_STEP;
                if (cc_find_amp > CC_FIND_MAX_AMP) cc_find_amp = CC_FIND_MAX_AMP;
            }
            cc_find_leg_t0 = now;
        }
        break;

    case CORNER_PHASE_CAPTURE:
        common = CC_CAPTURE_SPEED;
        diff_limit = cc_diff_limit(common);
        {
            float line_weight = (cc_iabs(remaining) <= 15) ? 1.0f : 0.25f;
            diff_cmd = cc_round(CC_LINE_KP * line_weight *
                                (float)(cc_line_pos - 350));
        }
        diff_cmd += cc_round(CC_HEAD_KP *
                             cc_norm180(cc_target_rel - cc_rel_yaw) * 0.35f);
        diff_cmd -= cc_round(CC_HEAD_KD * rate * 0.35f);
        diff_cmd = cc_clamp(diff_cmd, -diff_limit, diff_limit);
        cc_diff = diff_cmd;
        cc_output(common, cc_diff);

        if (lc.stable && (cc_iabs(remaining) <= (int)CC_TARGET_FAST_DEG))
        {
            cc_line_confirm++;
            if (cc_line_confirm >= CC_LINE_CONFIRM_FRAMES)
            {
                cc_finish();
            }
        }
        else
        {
            cc_line_confirm = 0;
        }
        if ((now - cc_line_seen_ms) > CC_LINE_LOST_MS)
        {
            cc_begin_find(now);
        }
        break;

    default:
        cc_begin_find(now);
        break;
    }
}

void Corner_Abort(void)
{
    cc_phase = CORNER_PHASE_IDLE;
    cc_fail_code = CORNER_FAIL_NONE;
    cc_diff = 0;
    Track_Stop();
    Track_Detect(1);
    Track_LineCandidateReset();
}

int Corner_IsBusy(void)
{
    return ((cc_phase == CORNER_PHASE_ARC) ||
            (cc_phase == CORNER_PHASE_BLEND) ||
            (cc_phase == CORNER_PHASE_FIND) ||
            (cc_phase == CORNER_PHASE_CAPTURE)) ? 1 : 0;
}

int Corner_GetPhase(void)      { return (int)cc_phase; }
int Corner_GetFail(void)       { return (int)cc_fail_code; }
int Corner_GetYaw(void)        { return cc_round(cc_yaw); }
int Corner_GetRemainingDeg(void) { return cc_remaining_deg(cc_yaw); }
int Corner_GetLastLinePos(void) { return cc_last_line_pos; }
int Corner_GetSearchStep(void) { return cc_find_step; }
