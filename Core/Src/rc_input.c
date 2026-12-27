#include "rc_input.h"

/* Receiver calibration values based on our tests */

#define CH1_MIN     1003.0f
#define CH1_CENTER  1503.0f
#define CH1_MAX     2000.0f

#define CH2_MIN     1011.0f
#define CH2_CENTER  1504.0f
#define CH2_MAX     2000.0f

#define CH3_MIN     1008.0f
#define CH3_MAX     1999.0f

#define CH4_MIN     1000.0f
#define CH4_CENTER  1496.0f
#define CH4_MAX     1996.0f

#define RC_DEADBAND 0.04f


/* Limit a value to the calibrated range */
static float constrain_float(float value, float min, float max)
{
    if (value < min) return min;
    if (value > max) return max;

    return value;
}


/* Convert a joystick axis into -1.0 to +1.0 */
static float normalize_axis(float raw,
                            float min,
                            float center,
                            float max)
{
    float output;

    raw = constrain_float(raw, min, max);

    if (raw >= center)
    {
        output = (raw - center) / (max - center);
    }
    else
    {
        output = (raw - center) / (center - min);
    }

    /* Apply deadband around the centre */
    if (output > -RC_DEADBAND && output < RC_DEADBAND)
    {
        return 0.0f;
    }

    /* Rescale remaining range */
    if (output > 0.0f)
    {
        output = (output - RC_DEADBAND) /
                 (1.0f - RC_DEADBAND);
    }
    else
    {
        output = (output + RC_DEADBAND) /
                 (1.0f - RC_DEADBAND);
    }

    return output;
}


/* Convert throttle into 0.0 to 1.0 */
static float normalize_throttle(float raw)
{
    raw = constrain_float(raw, CH3_MIN, CH3_MAX);

    return (raw - CH3_MIN) / (CH3_MAX - CH3_MIN);
}


/* Process all six receiver channels */
void RC_Input_Update(const IBUS_Data_t *raw,
                     RC_Input_t *processed)
{
    if (raw == NULL || processed == NULL)
    {
        return;
    }

    /* Receiver failsafe */
    if (raw->failsafe)
    {
        processed->roll = 0.0f;
        processed->pitch = 0.0f;
        processed->throttle = 0.0f;
        processed->yaw = 0.0f;

        processed->switch_a = false;
        processed->switch_b = false;

        processed->valid = false;

        return;
    }

    /* Joystick processing */
    processed->roll =
        normalize_axis(raw->ch[0],
                       CH1_MIN, CH1_CENTER, CH1_MAX);

    processed->pitch =
        normalize_axis(raw->ch[1],
                       CH2_MIN, CH2_CENTER, CH2_MAX);

    processed->throttle =
        normalize_throttle(raw->ch[2]);

    processed->yaw =
        normalize_axis(raw->ch[3],
                       CH4_MIN, CH4_CENTER, CH4_MAX);

    /* Switch processing */
    processed->switch_a = (raw->ch[4] > 1500);
    processed->switch_b = (raw->ch[5] > 1500);

    processed->valid = true;
}
