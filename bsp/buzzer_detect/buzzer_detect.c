#include "buzzer_detect.h"
#include "bsp_PWM.h"
#include "user_lib.h"
buzzer_detect_t buzzer_detect =
    {
        .loudness = 0.06f,
        .white_list =
            // (1 << RC_LOSE) |
            // (1 << GO_LEFT_1) |
            // (1 << GO_LEFT_2) |
            // (1 << GO_RIGHT_1) |
            // (1 << GO_RIGHT_2) |
            // (1 << DJ_LEFT_1) |
            // (1 << DJ_RIGHT_1) |
            // (1 << DM_LEFT_1) |
            // (1 << DM_RIGHT_1) |
        (1 << CAP_LOSE) |
        (1 << REFEREE_LOSE) |
        (1 << GIMBAL_LOSE) |
        (1 << TOF_LOSS) |
        (1 << NAN_EXIST) |
        (1 << PERIOD_DISORDER),
};
void buzzer_detect_init(void)
{
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
}
uint32_t debug_data = 0;
void buzzer_warning(float dwt_dt)
{
    for (uint16_t i = 0; i < DETECT_NUM; ++i)
    {
        debug_data = (buzzer_detect.white_list & (1 << i));
        if ((buzzer_detect.white_list & (1 << i)) != 0)
        {
            buzzer_detect.detect_state_union.loss_sum &= ~(1 << i);
            buzzer_detect.detect_loss_time[i] = 0.0f;
            continue;
        }

        buzzer_detect.detect_loss_time[i] += dwt_dt;
        if (buzzer_detect.detect_loss_time[i] > 1.0f)
        {
            buzzer_detect.detect_state_union.loss_sum |= (1 << i);
        }
        else
        {
            buzzer_detect.detect_state_union.loss_sum &= ~(1 << i);
        }
    }
    if (buzzer_detect.detect_state_union.loss_sum != 0)
    {
        for (uint16_t i = 0; i < DETECT_NUM; ++i)
        {

            if ((buzzer_detect.detect_state_union.loss_sum & (1 << i)) != 0)
            {
                buzzer_detect.buzzer_work_time += dwt_dt;
                switch (i)
                {
#if defined(DM_8009P_USED)
                case DM_8009_1:
                case DM_8009_2:
                case DM_8009_3:
                case DM_8009_4:
#elif defined(GO_8010_USED)
                case GO_LEFT_1:
                case GO_LEFT_2:
                case GO_RIGHT_1:
                case GO_RIGHT_2:
#endif
                case DJ_LEFT_1:
                case DJ_RIGHT_1:
                case DM_LEFT_1:
                case DM_RIGHT_1:
                    if (buzzer_detect.buzzer_work_time < 2.0f)
                    {
                        if (buzzer_detect.buzzer_work_time < 0.25f * (i + 1))
                        {
                            buzzer_detect.buzzer_work_parttime = loop_float_constrain(buzzer_detect.buzzer_work_time, 0.0f, 0.25f);
                            if (buzzer_detect.buzzer_work_parttime < 0.125f)
                                TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 249 * buzzer_detect.loudness);
                            else
                                TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 0);
                        }
                        else
                        {
                            TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 0);
                        }
                    }
                    else
                    {
                        buzzer_detect.buzzer_work_time = 0;
                        TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 0);
                    }
                    break;
                case CAP_LOSE:
                case RC_LOSE:
                case REFEREE_LOSE:
                case GIMBAL_LOSE:
                    if (buzzer_detect.buzzer_work_time < 1.0f)
                    {
                        if (buzzer_detect.buzzer_work_time < 0.3f)
                        {
                            TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 249 * buzzer_detect.loudness);
                        }
                        else
                        {
                            TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 0);
                        }
                    }
                    else if (buzzer_detect.buzzer_work_time < 2.0f)
                    {
                        if (buzzer_detect.buzzer_work_time < 0.25f * (i - 4 + 1))
                        {
                            buzzer_detect.buzzer_work_parttime = loop_float_constrain(buzzer_detect.buzzer_work_time, 0.0f, 0.25f);
                            if (buzzer_detect.buzzer_work_parttime < 0.125f)
                                TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 249 * buzzer_detect.loudness);
                            else
                                TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 0);
                        }
                        else
                        {
                            TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 0);
                        }
                    }
                    else
                    {
                        buzzer_detect.buzzer_work_time = 0;
                        TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 0);
                    }
                    break;
                case TOF_LOSS:
                case NAN_EXIST:
                case PERIOD_DISORDER:
                    if (buzzer_detect.buzzer_work_time < 1.0f)
                    {
                        if ((buzzer_detect.buzzer_work_time < 0.3f) ||
                            (buzzer_detect.buzzer_work_time > 0.5f && buzzer_detect.buzzer_work_time < 0.8f))
                        {
                            TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 249 * buzzer_detect.loudness);
                        }
                        else
                        {
                            TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 0);
                        }
                    }
                    else if (buzzer_detect.buzzer_work_time < 2.0f)
                    {
                        if (buzzer_detect.buzzer_work_time < 0.25f * (i - 8 + 1))
                        {
                            buzzer_detect.buzzer_work_parttime = loop_float_constrain(buzzer_detect.buzzer_work_time, 0.0f, 0.25f);
                            if (buzzer_detect.buzzer_work_parttime < 0.125f)
                                TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 249 * buzzer_detect.loudness);
                            else
                                TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 0);
                        }
                        else
                        {
                            TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 0);
                        }
                    }
                    else
                    {
                        buzzer_detect.buzzer_work_time = 0;
                        TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 0);
                    }
                default:
                    break;
                }

                return;
                /*loss*/
            }
            else
            {
                /*online*/
            }
        }
    }
    else
    {
        TIM_Set_PWM(&htim12, TIM_CHANNEL_2, 0);
        /*all online*/
    }
}
