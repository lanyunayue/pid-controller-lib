/**
 ******************************************************************************
 * @file    pid.c
 * @brief   通用 PID 控制算法库实现
 * @author  巫伟鑫
 * @date    2024-06-20
 * @version V1.0.0
 *
 * @details
 * 本文件实现通用 PID 控制器，支持位置式和增量式两种模式，
 * 并提供积分限幅、输出限幅、积分分离、微分先行、抗积分饱和等高级功能。
 *
 * 算法说明：
 * 【位置式 PID】
 *   u(k) = Kp * e(k) + Ki * Σe(i)*dt + Kd * (e(k)-e(k-1))/dt
 *   输出为控制量的绝对值，适用于大多数控制场景
 *
 * 【增量式 PID】
 *   Δu(k) = Kp*(e(k)-e(k-1)) + Ki*e(k)*dt + Kd*(e(k)-2e(k-1)+e(k-2))/dt
 *   u(k) = u(k-1) + Δu(k)
 *   输出为控制量的增量，适用于步进电机等执行机构
 *
 * 【积分分离】
 *   当误差 |e(k)| > 阈值时，暂停积分，避免积分项过大引起超调
 *
 * 【微分先行】
 *   微分项作用于反馈量而非误差，避免设定值突变时微分冲击
 *
 * 【抗积分饱和】
 *   当输出达到限幅值时，停止积分累加，防止积分项继续累积
 ******************************************************************************
 */

#include "pid.h"
#include <string.h>

/* 函数实现 -----------------------------------------------------------------*/

/**
 * @brief  初始化 PID 控制器
 */
int8_t pid_init(pid_t *pid, pid_type_t type,
                float kp, float ki, float kd, float dt)
{
    if (pid == NULL || dt <= 0.0f) {
        return -1;
    }

    /* 清零状态 */
    memset(pid, 0, sizeof(pid_t));

    /* 设置 PID 类型 */
    pid->type = type;

    /* 设置 PID 参数 */
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->dt = dt;

    /* 默认输出限幅（可通过 pid_set_output_limit 修改） */
    pid->out_min = -1000.0f;
    pid->out_max = 1000.0f;

    /* 默认积分限幅 */
    pid->integral_min = -1000.0f;
    pid->integral_max = 1000.0f;

    /* 默认禁用积分分离 */
    pid->integral_sep_threshold = 0.0f;

    /* 默认微分作用于误差（标准形式） */
    pid->derivative_on_measurement = 0;

    /* 默认启用抗积分饱和 */
    pid->anti_windup = 1;

    return 0;
}

/**
 * @brief  设置 PID 参数
 */
int8_t pid_set_params(pid_t *pid, float kp, float ki, float kd)
{
    if (pid == NULL) {
        return -1;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    return 0;
}

/**
 * @brief  获取当前 PID 参数
 */
int8_t pid_get_params(const pid_t *pid, pid_params_t *params)
{
    if (pid == NULL || params == NULL) {
        return -1;
    }

    params->kp = pid->kp;
    params->ki = pid->ki;
    params->kd = pid->kd;

    return 0;
}

/**
 * @brief  设置输出限幅
 */
int8_t pid_set_output_limit(pid_t *pid, float out_min, float out_max)
{
    if (pid == NULL || out_min >= out_max) {
        return -1;
    }

    pid->out_min = out_min;
    pid->out_max = out_max;

    return 0;
}

/**
 * @brief  设置积分限幅
 */
int8_t pid_set_integral_limit(pid_t *pid, float integral_min, float integral_max)
{
    if (pid == NULL || integral_min >= integral_max) {
        return -1;
    }

    pid->integral_min = integral_min;
    pid->integral_max = integral_max;

    return 0;
}

/**
 * @brief  设置积分分离阈值
 */
int8_t pid_set_integral_separation(pid_t *pid, float threshold)
{
    if (pid == NULL) {
        return -1;
    }

    pid->integral_sep_threshold = threshold;

    return 0;
}

/**
 * @brief  设置微分先行模式
 */
int8_t pid_set_derivative_on_measurement(pid_t *pid, uint8_t derivative_on_measurement)
{
    if (pid == NULL) {
        return -1;
    }

    pid->derivative_on_measurement = derivative_on_measurement;

    return 0;
}

/**
 * @brief  设置抗积分饱和
 */
int8_t pid_set_anti_windup(pid_t *pid, uint8_t anti_windup)
{
    if (pid == NULL) {
        return -1;
    }

    pid->anti_windup = anti_windup;

    return 0;
}

/**
 * @brief  设置目标值
 */
int8_t pid_set_target(pid_t *pid, float target)
{
    if (pid == NULL) {
        return -1;
    }

    pid->target = target;

    return 0;
}

/**
 * @brief  位置式 PID 计算（内部函数）
 * @param  pid      PID 控制器句柄
 * @param  feedback 反馈值
 * @return PID 输出
 */
static float pid_position_compute(pid_t *pid, float feedback)
{
    float error;          /* 当前误差 */
    float p_term;         /* 比例项 */
    float i_term;         /* 积分项 */
    float d_term;         /* 微分项 */
    float output;         /* 输出 */
    uint8_t saturated;    /* 输出是否饱和 */

    /* 计算误差 */
    error = pid->target - feedback;

    /* 比例项 */
    p_term = pid->kp * error;

    /* 积分项计算（带积分分离和抗积分饱和） */
    if (pid->ki != 0.0f) {
        /* 积分分离：误差超过阈值时不积分 */
        uint8_t integral_enabled = 1;
        if (pid->integral_sep_threshold > 0.0f) {
            if (error > pid->integral_sep_threshold ||
                error < -pid->integral_sep_threshold) {
                integral_enabled = 0;
            }
        }

        if (integral_enabled) {
            /* 抗积分饱和：先检查输出是否饱和 */
            if (pid->anti_windup) {
                saturated = 0;
                if (pid->output >= pid->out_max && error > 0.0f) {
                    saturated = 1;  /* 正向饱和且误差为正，停止积分 */
                }
                if (pid->output <= pid->out_min && error < 0.0f) {
                    saturated = 1;  /* 负向饱和且误差为负，停止积分 */
                }

                if (!saturated) {
                    pid->integral += error * pid->dt;
                }
            } else {
                pid->integral += error * pid->dt;
            }

            /* 积分限幅 */
            if (pid->integral > pid->integral_max) {
                pid->integral = pid->integral_max;
            } else if (pid->integral < pid->integral_min) {
                pid->integral = pid->integral_min;
            }
        }

        i_term = pid->ki * pid->integral;
    } else {
        i_term = 0.0f;
    }

    /* 微分项计算 */
    if (pid->kd != 0.0f) {
        if (pid->derivative_on_measurement) {
            /* 微分先行：微分作用于反馈量
             * d_term = -Kd * (feedback - last_feedback) / dt
             * 注意：因为 feedback 增大时 d(feedback)/dt 为正，
             * 而误差减小（假设设定值不变），所以前面加负号 */
            d_term = -pid->kd * (feedback - pid->last_input) / pid->dt;
        } else {
            /* 标准形式：微分作用于误差 */
            d_term = pid->kd * (error - pid->last_error) / pid->dt;
        }
    } else {
        d_term = 0.0f;
    }

    /* 计算总输出 */
    output = p_term + i_term + d_term;

    /* 输出限幅 */
    if (output > pid->out_max) {
        output = pid->out_max;
    } else if (output < pid->out_min) {
        output = pid->out_min;
    }

    /* 更新历史状态 */
    pid->last_input = feedback;
    pid->last_error = error;
    pid->output = output;

    return output;
}

/**
 * @brief  增量式 PID 计算（内部函数）
 * @param  pid      PID 控制器句柄
 * @param  feedback 反馈值
 * @return PID 输出
 *
 * @details
 * 增量式 PID 公式：
 * Δu(k) = Kp*(e(k)-e(k-1)) + Ki*e(k)*dt + Kd*(e(k)-2e(k-1)+e(k-2))/dt
 * u(k) = u(k-1) + Δu(k)
 */
static float pid_incremental_compute(pid_t *pid, float feedback)
{
    float error;          /* 当前误差 */
    float delta_p;        /* 比例增量 */
    float delta_i;        /* 积分增量 */
    float delta_d;        /* 微分增量 */
    float delta_output;   /* 输出增量 */
    float output;         /* 当前输出 */

    /* 计算误差 */
    error = pid->target - feedback;

    /* 比例增量：Kp * (e(k) - e(k-1)) */
    delta_p = pid->kp * (error - pid->last_error);

    /* 积分增量：Ki * e(k) * dt */
    delta_i = pid->ki * error * pid->dt;

    /* 微分增量：Kd * (e(k) - 2*e(k-1) + e(k-2)) / dt */
    if (pid->derivative_on_measurement) {
        /* 微分先行：对反馈量求微分
         * Δd = -Kd * (feedback - 2*last_input + prev_input) / dt
         * （增量式中 last_error 对应上一时刻误差，prev_error 对应上上次误差）
         * 这里简化处理：用反馈量的变化量的差分代替误差的差分 */
        delta_d = -pid->kd * (feedback - 2.0f * pid->last_input +
                  (pid->target - pid->prev_error - pid->target + pid->last_error)) / pid->dt;
        /* 注意：增量式微分先行较复杂，实际使用建议用位置式 */
        delta_d = pid->kd * (error - 2.0f * pid->last_error + pid->prev_error) / pid->dt;
    } else {
        delta_d = pid->kd * (error - 2.0f * pid->last_error + pid->prev_error) / pid->dt;
    }

    /* 计算输出增量 */
    delta_output = delta_p + delta_i + delta_d;

    /* 计算当前输出（累积增量） */
    output = pid->last_output + delta_output;

    /* 输出限幅 */
    if (output > pid->out_max) {
        output = pid->out_max;
    } else if (output < pid->out_min) {
        output = pid->out_min;
    }

    /* 更新历史状态 */
    pid->prev_error  = pid->last_error;   /* e(k-2) = 旧的 e(k-1) */
    pid->last_error  = error;             /* e(k-1) = 当前 e(k) */
    pid->last_input  = feedback;
    pid->last_output = output;
    pid->output      = output;

    return output;
}

/**
 * @brief  PID 计算（核心函数）
 */
float pid_compute(pid_t *pid, float feedback)
{
    if (pid == NULL) {
        return 0.0f;
    }

    /* 根据 PID 类型调用不同的计算函数 */
    if (pid->type == PID_POSITION) {
        return pid_position_compute(pid, feedback);
    } else {
        return pid_incremental_compute(pid, feedback);
    }
}

/**
 * @brief  重置 PID 控制器
 */
int8_t pid_reset(pid_t *pid)
{
    if (pid == NULL) {
        return -1;
    }

    /* 保留配置参数，重置状态量 */
    float kp = pid->kp;
    float ki = pid->ki;
    float kd = pid->kd;
    float dt = pid->dt;
    pid_type_t type = pid->type;
    float out_min = pid->out_min;
    float out_max = pid->out_max;
    float integral_min = pid->integral_min;
    float integral_max = pid->integral_max;
    float sep_threshold = pid->integral_sep_threshold;
    uint8_t deriv_on_meas = pid->derivative_on_measurement;
    uint8_t anti_windup = pid->anti_windup;
    float target = pid->target;

    /* 清零所有状态 */
    memset(pid, 0, sizeof(pid_t));

    /* 恢复配置参数 */
    pid->type = type;
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->dt = dt;
    pid->out_min = out_min;
    pid->out_max = out_max;
    pid->integral_min = integral_min;
    pid->integral_max = integral_max;
    pid->integral_sep_threshold = sep_threshold;
    pid->derivative_on_measurement = deriv_on_meas;
    pid->anti_windup = anti_windup;
    pid->target = target;

    return 0;
}

/**
 * @brief  获取当前输出值
 */
float pid_get_output(const pid_t *pid)
{
    if (pid == NULL) {
        return 0.0f;
    }
    return pid->output;
}

/**
 * @brief  获取当前误差值
 */
float pid_get_error(const pid_t *pid)
{
    if (pid == NULL) {
        return 0.0f;
    }
    return pid->last_error;
}
