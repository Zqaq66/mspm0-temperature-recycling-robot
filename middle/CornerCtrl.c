#include "CornerCtrl.h"

#include "XunJi.h"
#include "Motor.h"
#include "Timer.h"
#include "imu_uart_driver.h"
#include "ImuTurn.h"
#include <stdio.h>

#define CC_IMU_OFF_MS          300U
#define CC_ARC_TIMEOUT_MS      5000U
#define CC_FIND_TIMEOUT_MS     6000U
#define CC_BLEND_TIMEOUT_MS     600U
#define CC_CAPTURE_TIMEOUT_MS   1000U

#define CC_LINE_START_DEG       45.0f
#define CC_LINE_READY_DEG       68.0f
#define CC_TARGET_TOL_DEG        5.0f
#define CC_TARGET_FAST_DEG       8.0f
#define CC_TURN_SLOW_DEG        35.0f

#define CC_HEAD_KP              2.0f
#define CC_HEAD_KD              0.70f
#define CC_LINE_KP              1.20f

/* Sharp turns spin on the spot: outer +V, inner -V. */
#define CC_TURN_SPIN_PCT         100
#define CC_TURN_SPIN_MAX         360
#define CC_TURN_SPIN_MIN         150
#define CC_STEER_REVERSE_MIN    (-300)

#define CC_FIND_SPEED            130
#define CC_FIND_AMP_STEP          10
#define CC_FIND_MAX_AMP           45
#define CC_FIND_LEG_MIN_MS       350U
#define CC_FIND_LEG_MAX_MS       550U
#define CC_FIND_LEVELS             5

#define CC_CAPTURE_SPEED         175
#define CC_LINE_CONFIRM_FRAMES     3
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
static int      cc_last_left   = 0;
static int      cc_last_right  = 0;
static int      cc_line_pos    = -1;
static int      cc_last_line_pos = 350;
static int      cc_line_confirm = 0;
static int8_t   cc_last_line_side = 0;
static uint32_t cc_line_seen_ms = 0U;

static int      cc_find_step   = 0;
static int8_t   cc_find_first_dir = 1;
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

static int cc_turn_spin_speed(void)
{
    int speed = (cc_base_speed * CC_TURN_SPIN_PCT) / 100;

    if (speed < CC_TURN_SPIN_MIN) speed = CC_TURN_SPIN_MIN;
    if (speed > CC_TURN_SPIN_MAX) speed = CC_TURN_SPIN_MAX;
    return speed;
}

static int cc_turn_spin(int remaining)
{
    int speed = cc_turn_spin_speed();
    int abs_remaining = cc_iabs(remaining);

    if (abs_remaining < (int)CC_TURN_SLOW_DEG)
    {
        speed = (speed * abs_remaining) / (int)CC_TURN_SLOW_DEG;
    }

    if ((remaining * cc_dir) < 0)
    {
        return -cc_dir * speed;
    }
    return cc_dir * speed;
}

static int cc_diff_limit(int common)
{
    int limit = common - CC_STEER_REVERSE_MIN;
    if (limit < 20) limit = 20;
    if (limit > 420) limit = 420;
    return limit;
}

static void cc_output(int common, int diff)
{
    int left;
    int right;

    diff = cc_clamp(diff, -cc_diff_limit(common), cc_diff_limit(common));
    left  = cc_clamp(common + diff, -999, 999);
    right = cc_clamp(common - diff, -999, 999);
    cc_last_left  = left;
    cc_last_right = right;
    track_speed = common;
    track_left_pwm = left;
    track_right_pwm = right;
    Motor_SetLeftPWM(left);
    Motor_SetRightPWM(right);
}

static void cc_output_spin(int spin)
{
    int left;
    int right;

    spin = cc_clamp(spin, -999, 999);
    left  = spin;
    right = -spin;
    cc_last_left  = left;
    cc_last_right = right;
    track_speed = cc_iabs(spin);
    track_left_pwm = left;
    track_right_pwm = right;
    Motor_SetLeftPWM(left);
    Motor_SetRightPWM(right);
}

static void cc_fail(int reason)
{
    cc_fail_code = (uint8_t)reason;
    cc_phase = CORNER_PHASE_FAIL;
    printf("CORNER,FAIL,d=%d,e=%d,p=%d,f=%d,l=%d,r=%d\r\n",
           (int)cc_dir, cc_round(cc_rel_yaw), cc_last_line_pos,
           (int)cc_fail_code, cc_last_left, cc_last_right);
    Track_Stop();
    Track_Detect(1);
    Track_LineCandidateReset();
}

static void cc_finish(void)
{
    cc_phase = CORNER_PHASE_DONE;
    printf("CORNER,DONE,d=%d,e=%d,p=%d,l=%d,r=%d\r\n",
           (int)cc_dir, cc_round(cc_rel_yaw), cc_last_line_pos,
           cc_last_left, cc_last_right);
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
    cc_find_first_dir = cc_find_dir;
    printf("CORNER,FIND,d=%d,e=%d,p=%d\r\n",
           (int)cc_dir, cc_round(cc_rel_yaw), cc_last_line_pos);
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
    cc_last_left = 0;
    cc_last_right = 0;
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
    cc_diff = 0;
    cc_line_pos = -1;
    cc_last_line_pos = 350;
    cc_last_line_side = 0;
    cc_line_confirm = 0;
    cc_fail_code = CORNER_FAIL_NONE;
    cc_t0 = now;
    cc_state_t0 = now;
    cc_find_step = 0;
    cc_find_first_dir = dir;
    cc_find_dir = dir;
    cc_find_amp = CC_FIND_AMP_STEP;
    cc_phase = CORNER_PHASE_ARC;

    Track_Detect(0);
    Track_LineCandidateReset();
    Motor_Enable();
    cc_output_spin(cc_dir * cc_turn_spin_speed());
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
        cc_output_spin(cc_turn_spin(remaining));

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
        diff_cmd = 0;
        if (lc.valid) diff_cmd = cc_round(CC_LINE_KP * (float)(lc.pos - 350));
        diff_cmd -= cc_round(CC_HEAD_KD * rate * 0.15f);
        diff_cmd = cc_clamp(diff_cmd, -diff_limit, diff_limit);
        cc_diff = diff_cmd;
        cc_output(common, cc_diff);
        if (lc.stable)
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
        {
            int heading_err;
            uint32_t leg_ms;

        common = CC_FIND_SPEED;
        diff_limit = cc_diff_limit(common);
        heading_err = cc_round(cc_norm180(
            (float)(cc_find_dir * cc_find_amp) - cc_rel_yaw));
        diff_cmd = cc_round(CC_HEAD_KP *
                            (float)heading_err);
        diff_cmd -= cc_round(CC_HEAD_KD * rate);
        diff_cmd = cc_clamp(diff_cmd, -diff_limit, diff_limit);
        cc_diff = diff_cmd;
        cc_output(common, cc_diff);
        if (lc.valid)
        {
            cc_begin_capture(now);
            return;
        }
        leg_ms = now - cc_find_leg_t0;
        if (((leg_ms >= CC_FIND_LEG_MIN_MS) &&
             (cc_iabs(heading_err) <= 4) && (cc_abs(rate) < 15.0f)) ||
            (leg_ms >= CC_FIND_LEG_MAX_MS))
        {
            cc_find_step++;
            if (cc_find_step >= (2 * CC_FIND_LEVELS))
            {
                cc_fail(CORNER_FAIL_LINE);
                return;
            }
            cc_find_dir = ((cc_find_step & 1) != 0)
                          ? -cc_find_first_dir : cc_find_first_dir;
            cc_find_amp = CC_FIND_AMP_STEP +
                          (CC_FIND_AMP_STEP * (cc_find_step / 2));
            if (cc_find_amp > CC_FIND_MAX_AMP) cc_find_amp = CC_FIND_MAX_AMP;
            cc_find_leg_t0 = now;
        }
        break;
        }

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
