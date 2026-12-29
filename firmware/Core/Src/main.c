/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ===== Motor-control configuration ======================================= */
#define MOTOR_PWM_ARR              8499U       /* 170 MHz / (8499 + 1) = 20 kHz, matches the .ioc */
#define MOTOR_START_DUTY_PERCENT   0U

/* Bourns 3382G, 10k: wiper 1.45k from the 3.3 V end released, 9k at full
   press. Other end to GND through 2.2k. Expected: released about 3500
   (2.8 V), full about 1015 (0.82 V). IDLE is set a little low so released
   reads 0% even with the resistor missing or the pull-down at its weakest.
   Fine-tune from pedal_raw in Live Expressions. */
#define PEDAL_RAW_IDLE       3400U
#define PEDAL_RAW_FULL       1045U
#define PEDAL_DEADBAND_RAW     80U
#define PEDAL_MAX_DUTY         100U

/* 1 = ignore the pedal and take duty from bench_duty. Set to 0 for the car. */
#define BENCH_NO_PEDAL          0

/* Motor winding current limit. Duty backs off above this. With CSA gain 5
   and 5 mOhm shunts, linear sensing extends to +/-56 A (+/-66 A rail). */
#define MOTOR_CURRENT_LIMIT_A  30.0f   /* 1.5x the board's 20 A continuous rating
                                          and 4.5 W peak in 2 W shunts (3.0 W avg):
                                          brief launch bursts only, not sustained
                                          or stalled */

/* Fast limit, checked every PWM cycle (20 kHz) in the ADC interrupt. Above
   +FAST_LIMIT_A the next PWM cycle is skipped; below -FAST_LIMIT_A
   (braking) all phases float. Sits above the loop limit so it only catches
   spikes, within the +/-56 A linear CSA range (gain 5, 5 mOhm) and well
   below the 50 A hardware SEN_OCP trip. */
#define FAST_LIMIT_A           35.0f   /* keep above MOTOR_CURRENT_LIMIT_A, below 50 A SEN_OCP */

/* Pedal must read released for this many loops (about 0.2 s) after
   power-up before the motor will drive. */
#define PEDAL_ARM_LOOPS        20U

/* Speed matching: never apply less duty than the motor's speed needs. */
/* The duty that matches the motor's speed = RPM x 100 / (Kv x supply volts).
   Calculated, not learned: learning while current flowed gave a ratio
   several times too high under load (jolting, overcurrent). */
#define MOTOR_KV_RPM_PER_V     12.0f /* motor spec, confirmed on the bench */
#define BATTERY_VOLTS          51.2f /* measured battery voltage. Update it if the
                                        battery is charged or run down a lot, and
                                        when running from a bench supply. */
#define MATCH_DUTY_PER_RPM     (100.0f / (MOTOR_KV_RPM_PER_V * BATTERY_VOLTS))

/* 1 = speed matching on. 0 = off: easing off steps down 1% per loop and
   pressing again starts from 1%, so wait for the car to stop before
   pressing again. (The overcurrent trips turned out to be the inverted
   current reading, not speed matching.) */
#define SPEED_MATCHING          1
#define LEARN_MIN_RPM          30U   /* note the driving direction above this speed */
#define REGEN_CATCHUP_A        3.0f  /* braking current that makes the duty rise to stop braking */
#define STEPDOWN_MIN_A         0.5f  /* easing off: lower the duty only while still driving */
#define FLYING_START_BACKOFF    1U   /* rejoin this many % under the matched duty */
#define COAST_MARGIN            3U   /* only coast when asked for this many % below the speed */

/* DRV8353RS control pins */
#define DRV_NCS_PORT       GPIOA
#define DRV_NCS_PIN        GPIO_PIN_4
#define DRV_ENABLE_PORT    GPIOA
#define DRV_ENABLE_PIN     GPIO_PIN_6
#define DRV_NFAULT_PORT    GPIOF
#define DRV_NFAULT_PIN     GPIO_PIN_1

/* 3x-PWM inputs: INHx are TIM1 PWM outputs */
/* INHA = PA8 / TIM1_CH1
 * INHB = PA9 / TIM1_CH2
 * INHC = PA10 / TIM1_CH3
 */

/* 3x-PWM phase enables / Hi-Z controls: INLx MUST be GPIO outputs */
#define DRV_INLA_PORT      GPIOA
#define DRV_INLA_PIN       GPIO_PIN_7
#define DRV_INLB_PORT      GPIOB
#define DRV_INLB_PIN       GPIO_PIN_0
#define DRV_INLC_PORT      GPIOF
#define DRV_INLC_PIN       GPIO_PIN_0

#define PHASE_FLOAT   0U
#define PHASE_LOW     1U
#define PHASE_PWM     2U

/* Hall inputs */
#define HALL_H1_PORT       GPIOB
#define HALL_H1_PIN        GPIO_PIN_6
#define HALL_H2_PORT       GPIOA
#define HALL_H2_PIN        GPIO_PIN_15
#define HALL_H3_PORT       GPIOB
#define HALL_H3_PIN        GPIO_PIN_7

/* DRV8353 register addresses */
#define DRV_REG_FAULT1     0x00U
#define DRV_REG_VGS2       0x01U
#define DRV_REG_CTRL       0x02U
#define DRV_REG_GATE_HS    0x03U
#define DRV_REG_GATE_LS    0x04U


/* Driver Control register: PWM_MODE[6:5] = 01b => 3x PWM */
#define DRV_CTRL_3X_PWM    0x0020U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;

ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;

FDCAN_HandleTypeDef hfdcan1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */
volatile uint8_t  motor_enabled = 0U;
volatile uint8_t  motor_fault_latched = 0U;
volatile uint8_t  hall_state = 0U;
volatile uint8_t  drv_spi_ok = 0U;
volatile uint16_t drv_fault1 = 0U;
volatile uint16_t drv_fault2 = 0U;
volatile uint16_t drv_ctrl_readback = 0U;
volatile uint16_t drv_gate_hs_readback = 0U;
volatile uint16_t drv_gate_ls_readback = 0U;

volatile uint8_t phase_a_cmd = PHASE_FLOAT;
volatile uint8_t phase_b_cmd = PHASE_FLOAT;
volatile uint8_t phase_c_cmd = PHASE_FLOAT;

// For hall_state debugging
volatile uint32_t hall1_irq_count = 0;
volatile uint32_t hall2_irq_count = 0;
volatile uint32_t hall3_irq_count = 0;

volatile uint16_t last_exti_pin = 0;

volatile uint32_t adc1_raw = 0;
volatile uint32_t adc2_raw = 0;

#define CSA_AMPS_PER_COUNT  (3.3f / 4095.0f / (5.0f * 0.005f))
volatile float adc1_zero = 2048.0f;
volatile float adc2_zero = 2048.0f;
volatile float phase_a_amps = 0.0f;
volatile float phase_b_amps = 0.0f;
volatile float motor_amps = 0.0f;
volatile float input_amps = 0.0f;


volatile float adc1_voltage = 0.0f;
volatile float adc2_voltage = 0.0f;

volatile uint32_t adc1_min = 4095;
volatile uint32_t adc1_max = 0;
volatile uint32_t adc2_min = 4095;
volatile uint32_t adc2_max = 0;

static uint32_t motor_pwm_compare = 0U;

// For CAN bus RPM data
#define MOTOR_POLE_PAIRS       23U
#define HALL_EDGES_PER_REV     (6U * MOTOR_POLE_PAIRS)  // 138

volatile uint32_t hall_period_us = 0;
volatile uint32_t last_hall_time_us = 0;
volatile uint32_t last_hall_tick_ms = 0;

volatile uint32_t pedal_raw = 0U;
volatile float pedal_voltage = 0.0f;
volatile uint8_t pedal_duty = 0U;   /* requested duty */
volatile uint8_t motor_duty = 0U;   /* duty actually applied, after the ramp */

/* Speed matching. duty_per_rpm x RPM is the duty the motor's own voltage
   needs right now. Set it to 0 in Live Expressions to switch speed
   matching off (then easing off steps down 1% per loop and rejoining
   starts from 1%). */
volatile float    duty_per_rpm = SPEED_MATCHING ? MATCH_DUTY_PER_RPM : 0.0f;
volatile uint8_t  match_duty = 0U;      /* duty that matches the present speed */
volatile uint16_t motor_rpm = 0U;
volatile int8_t   hall_dir = 0;         /* +1 = forward through hall_seq, -1 = backward */
volatile int8_t   motor_dir = 0;        /* hall_dir seen while driving */

volatile uint8_t  current_limited = 0U; /* 1 while the current limit is holding duty back */
volatile uint32_t fast_limit_hits = 0U; /* PWM cycles skipped by the fast limit (driving) */
volatile uint32_t fast_brake_hits = 0U; /* times the fast limit floated the phases (braking) */
volatile float    motor_amps_peak = 0.0f; /* highest driving current seen; type 0 to reset */
volatile uint8_t  pedal_armed = 0U;     /* 1 once the pedal has read released after power-up */
volatile float    pedal_filt = 0.0f;    /* smoothed pedal_raw, used for the duty */
volatile uint8_t  pedal_check = 0U;     /* bench mode: duty the pedal WOULD ask for (not used) */
volatile uint16_t drv_ocp_readback = 0U;
volatile uint16_t drv_csa_readback = 0U;

#if BENCH_NO_PEDAL
/* Type 0 to 100 in Live Expressions. Duty ramps toward this value. */
volatile uint8_t bench_duty = 0U;
#endif

/* 0 = none, 1 = driver nFAULT, 2 = pedal out of range */
volatile uint8_t stop_reason = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_TIM1_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

static uint16_t Motor_GetRPM(void);
static HAL_StatusTypeDef CAN_SendRPM(uint16_t rpm);
static void Motor_UpdateThrottle(uint8_t duty_percent);
static void MotorControl_ConfigureLowSideGPIO(void);
static void Motor_AllOff(void);
static uint8_t Motor_ReadHallState(void);
static void Motor_SetDutyPercent(uint8_t duty_percent);
static inline uint8_t Motor_SelectCurrent(float ia, float ib, float *out_amps);
static void Motor_Commutate(uint8_t hall);
static void Motor_Start(void);
static void Motor_Stop(void);

volatile uint16_t drv_pre_ctrl = 0;
volatile uint16_t drv_pre_hs   = 0;
volatile uint16_t drv_pre_ls   = 0;

volatile uint8_t hall_debug = 0U;

static uint16_t DRV8353_Transfer16(uint16_t tx_word);
static void DRV8353_WriteReg(uint8_t address, uint16_t data);
static uint16_t DRV8353_ReadReg(uint8_t address);
static uint8_t DRV8353_Init3xPWM(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ------------------------------------------------------------------------- */
/* Throttle and pedal helpers                                                */
/* ------------------------------------------------------------------------- */

static void Motor_UpdateThrottle(uint8_t duty_percent)
{
    /* Keep the Hall interrupt from commutating halfway through this update. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    Motor_SetDutyPercent(duty_percent);

    /* Zero throttle: float all phases so the motor coasts instead of braking.
       The main loop re-commutates once duty is above zero again. */
    if ((motor_enabled != 0U) && (motor_pwm_compare == 0U))
    {
        Motor_AllOff();
    }
    /* Immediately update whichever phase is currently PWM-driven. */
    else if (motor_enabled != 0U)
    {
        if (phase_a_cmd == PHASE_PWM)
        {
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, motor_pwm_compare);
        }

        if (phase_b_cmd == PHASE_PWM)
        {
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, motor_pwm_compare);
        }

        if (phase_c_cmd == PHASE_PWM)
        {
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, motor_pwm_compare);
        }
    }

    __set_PRIMASK(primask);
}

/* Read the pedal 5 times about 12 us apart (spread across a PWM period)
   and return the middle value, which throws out spikes from motor
   switching noise. Returns 0xFFFF if the ADC doesn't respond. */
static uint16_t Pedal_ReadMedian(void)
{
    uint16_t s[5];

    for (uint8_t i = 0U; i < 5U; i++)
    {
        HAL_ADC_Start(&hadc2);
        if (HAL_ADC_PollForConversion(&hadc2, 2U) != HAL_OK)
        {
            HAL_ADC_Stop(&hadc2);
            return 0xFFFFU;
        }
        s[i] = (uint16_t)HAL_ADC_GetValue(&hadc2);
        HAL_ADC_Stop(&hadc2);

        for (volatile uint16_t d = 0U; d < 200U; d++)
        {
        }
    }

    /* Insertion sort, then take the middle. */
    for (uint8_t i = 1U; i < 5U; i++)
    {
        uint16_t v = s[i];
        uint8_t j = i;
        while ((j > 0U) && (s[j - 1U] > v))
        {
            s[j] = s[j - 1U];
            j--;
        }
        s[j] = v;
    }
    return s[2];
}

static uint8_t Pedal_ToDuty(uint16_t raw)
{
    const uint32_t active_start = PEDAL_RAW_IDLE - PEDAL_DEADBAND_RAW;
    const uint32_t span = active_start - PEDAL_RAW_FULL;

    /* Pedal voltage falls as it is pressed. */
    if (raw >= active_start)
    {
        return 0U;
    }

    if (raw <= PEDAL_RAW_FULL)
    {
        return PEDAL_MAX_DUTY;
    }

    return (uint8_t)(((active_start - raw) * PEDAL_MAX_DUTY + (span / 2U)) / span);
}

/* Note which way the wheel turns when the motor is driving it, so speed
   matching is skipped if the wheel is rolling the other way. Until the
   first drive after power-up, rejoining starts from 1%. Call once per
   loop, before Throttle_Apply. */
static void Throttle_Learn(uint16_t rpm)
{
    if ((motor_enabled != 0U) && (motor_fault_latched == 0U) &&
        (motor_duty > 0U) && (rpm >= LEARN_MIN_RPM) && (motor_amps > 1.0f))
    {
        motor_dir = hall_dir;
    }
}

/* Turn the requested duty into the applied duty without ever braking.
   - Raising: ramps up 1% per loop.
   - Lowering below what the present speed needs, or to 0: coasts (all
     phases float) until the motor has slowed to the requested duty.
   - Rejoining while still spinning: starts at the duty that matches the
     speed, then ramps, so there's no current step either way.
   - Current limit: no ramping up above 90% of MOTOR_CURRENT_LIMIT_A, and
     the duty backs off while above it.
   - Braking current while ramping up (the estimate came out low, e.g.
     battery below 50 V): the duty catches up faster.
   With duty_per_rpm set to 0, lowering steps down 1% per loop. */
static uint8_t Throttle_Apply(uint8_t target, uint16_t rpm)
{
    static uint8_t applied = 0U;
    uint8_t known = (duty_per_rpm > 0.0f) ? 1U : 0U;
    uint8_t match = 0U;
    float amps = motor_amps;
    uint8_t near_limit = (amps > (0.9f * MOTOR_CURRENT_LIMIT_A)) ? 1U : 0U;

    /* 0 if speed matching is off, stopped, turning the other way, or not
       yet driven since power-up. */
    if ((known != 0U) && (rpm > 0U) && (hall_dir == motor_dir))
    {
        float m = duty_per_rpm * (float)rpm;
        match = (m >= 100.0f) ? 100U : (uint8_t)m;
    }
    match_duty = match;

    if (target == 0U)
    {
        applied = 0U;                           /* coast */
    }
    else if (applied == 0U)
    {
        /* Coasting or stopped: rejoin once the speed is down to the
           requested duty, starting at the duty that matches it. */
        if (match <= target)
        {
            applied = (match > (FLYING_START_BACKOFF + 1U))
                    ? (uint8_t)(match - FLYING_START_BACKOFF) : 1U;
        }
    }
    else if (target < applied)
    {
        /* Easing off. Dropping the duty faster than a heavy car slows makes
           the motor brake, with no limit on that current (it tripped the
           50 A shunt protection under load). So: */
        if ((known != 0U) && (match > (uint8_t)(target + COAST_MARGIN)))
        {
            applied = 0U;                       /* well below the speed: coast */
        }
        else if (amps > STEPDOWN_MIN_A)
        {
            applied--;                          /* still driving: ease down 1% */
        }
        /* Otherwise the duty is already at the car's speed: hold it and let
           the car slow on its own, then keep easing down. */
    }
    else if ((target > applied) && (near_limit == 0U))
    {
        applied++;                              /* ramp up 1% per loop */
    }

    /* Braking limit: braking current means the duty is below the motor's
       speed. Raise it 2% per loop until the braking stops. This can go
       above the pedal request briefly; it still isn't pushing the car. */
    if ((applied > 0U) && (amps < -REGEN_CATCHUP_A))
    {
        applied = (applied <= 98U) ? (uint8_t)(applied + 2U) : 100U;
    }

    /* Over the current limit: back off, faster if well over. Stays at 1%
       or more so the motor keeps being driven. */
    if ((amps > MOTOR_CURRENT_LIMIT_A) && (applied > 1U))
    {
        uint8_t step = (amps > (1.5f * MOTOR_CURRENT_LIMIT_A)) ? 3U : 1U;
        applied = (applied > (uint8_t)(step + 1U)) ? (uint8_t)(applied - step) : 1U;
    }
    current_limited = near_limit;

    return applied;
}

/* ------------------------------------------------------------------------- */
/* DRV8353 SPI helpers                                                       */
/* ------------------------------------------------------------------------- */

static void DRV8353_CS_HighDelay(void)
{
    /* DRV8353 requires nSCS high for at least 400 ns between words.
       At 170 MHz this loop is comfortably longer than that. */
    for (volatile uint32_t i = 0U; i < 100U; i++)
    {
        __NOP();
    }
}

static uint16_t DRV8353_Transfer16(uint16_t tx_word)
{
    uint16_t rx_word = 0U;

    HAL_GPIO_WritePin(DRV_NCS_PORT, DRV_NCS_PIN, GPIO_PIN_RESET);

    if (HAL_SPI_TransmitReceive(&hspi1,
                                (uint8_t *)&tx_word,
                                (uint8_t *)&rx_word,
                                1U,
                                100U) != HAL_OK)
    {
        HAL_GPIO_WritePin(DRV_NCS_PORT, DRV_NCS_PIN, GPIO_PIN_SET);
        return 0xFFFFU;
    }

    HAL_GPIO_WritePin(DRV_NCS_PORT, DRV_NCS_PIN, GPIO_PIN_SET);
    DRV8353_CS_HighDelay();

    return rx_word;
}

static void DRV8353_WriteReg(uint8_t address, uint16_t data)
{
    /* B15 = 0 (write), B14:B11 = address, B10:B0 = data */
    uint16_t word = (((uint16_t)address & 0x0FU) << 11) |
                    (data & 0x07FFU);
    (void)DRV8353_Transfer16(word);
}

static uint16_t DRV8353_ReadReg(uint8_t address)
{
    /* B15 = 1 (read), B14:B11 = address */
    uint16_t word = 0x8000U |
                    (((uint16_t)address & 0x0FU) << 11);
    return DRV8353_Transfer16(word) & 0x07FFU;
}

/* ------------------------------------------------------------------------- */
/* Motor phase / Hall helpers                                                */
/* ------------------------------------------------------------------------- */

static void MotorControl_ConfigureLowSideGPIO(void)
{
    /* INLA/B/C are phase enables in 3x-PWM mode, so they need to be plain
       GPIO outputs, starting low so every phase powers up floating. */
    GPIO_InitTypeDef gpio = {0};

    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    gpio.Pin = DRV_INLA_PIN;
    HAL_GPIO_Init(DRV_INLA_PORT, &gpio);

    gpio.Pin = DRV_INLB_PIN;
    HAL_GPIO_Init(DRV_INLB_PORT, &gpio);

    gpio.Pin = DRV_INLC_PIN;
    HAL_GPIO_Init(DRV_INLC_PORT, &gpio);

    HAL_GPIO_WritePin(DRV_INLA_PORT, DRV_INLA_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DRV_INLB_PORT, DRV_INLB_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DRV_INLC_PORT, DRV_INLC_PIN, GPIO_PIN_RESET);
}

static void Motor_AllOff(void)
{
    /* INLx = 0 forces that half-bridge to Hi-Z in DRV8353 3x-PWM mode. */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);

    HAL_GPIO_WritePin(DRV_INLA_PORT, DRV_INLA_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DRV_INLB_PORT, DRV_INLB_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DRV_INLC_PORT, DRV_INLC_PIN, GPIO_PIN_RESET);

    phase_a_cmd = PHASE_FLOAT;
    phase_b_cmd = PHASE_FLOAT;
    phase_c_cmd = PHASE_FLOAT;

}

static uint8_t Motor_ReadHallState(void)
{
    uint8_t h1 = (HAL_GPIO_ReadPin(HALL_H1_PORT, HALL_H1_PIN) == GPIO_PIN_SET) ? 1U : 0U;
    uint8_t h2 = (HAL_GPIO_ReadPin(HALL_H2_PORT, HALL_H2_PIN) == GPIO_PIN_SET) ? 1U : 0U;
    uint8_t h3 = (HAL_GPIO_ReadPin(HALL_H3_PORT, HALL_H3_PIN) == GPIO_PIN_SET) ? 1U : 0U;

    return (uint8_t)((h1 << 2) | (h2 << 1) | h3);
}

static void Motor_SetDutyPercent(uint8_t duty_percent)
{
    if (duty_percent > 100U)
    {
        duty_percent = 100U;
    }

    /* Use actual TIM1 ARR so this stays correct if ARR is later changed.
       Allow CCR == arr + 1 for true 100% duty (no 1-tick off-pulse). */
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
    uint32_t full = arr + 1U;
    motor_pwm_compare = (full * (uint32_t)duty_percent) / 100U;

    if (motor_pwm_compare > full)
    {
        motor_pwm_compare = full;
    }
}

/* Prefer the always-on PHASE_LOW leg (valid 0-100% duty) before falling back
   to PHASE_PWM (valid during PWM off-time below ~94% duty). Returns 0 when
   all phases are floating. */
static inline uint8_t Motor_SelectCurrent(float ia, float ib, float *out_amps)
{
    uint8_t pa = phase_a_cmd;
    uint8_t pb = phase_b_cmd;

    if (pa == PHASE_LOW)
    {
        *out_amps = ia;
        return 1U;
    }
    if (pb == PHASE_LOW)
    {
        *out_amps = ib;
        return 1U;
    }
    if (pa == PHASE_PWM)
    {
        *out_amps = -ia;
        return 1U;
    }
    if (pb == PHASE_PWM)
    {
        *out_amps = -ib;
        return 1U;
    }

    *out_amps = 0.0f;
    return 0U;
}

static uint16_t Motor_GetRPM(void)
{
    uint32_t period_us;
    uint32_t last_edge_ms;

    /*
     * Copy interrupt-controlled variables into local variables.
     * Prevents the interrupt from changing them while being read.
     */
    uint32_t interrupt_state = __get_PRIMASK();
    __disable_irq();

    period_us = hall_period_us;
    last_edge_ms = last_hall_tick_ms;

    if (!interrupt_state)
    {
        __enable_irq();
    }

    /* No valid reading yet or motor has stopped. */
    if (period_us == 0U ||
        (HAL_GetTick() - last_edge_ms) > 500U)
    {
        return 0U;
    }

    /*
     * RPM = 60,000,000 /
     *       (138 Hall edges/revolution × period in microseconds)
     */
    uint32_t rpm =
        60000000UL /
        (HALL_EDGES_PER_REV * period_us);

    if (rpm > 65535U)
    {
        rpm = 65535U;
    }

    return (uint16_t)rpm;
}

static HAL_StatusTypeDef CAN_SendRPM(uint16_t rpm)
{
    FDCAN_TxHeaderTypeDef header = {0};
    uint8_t data[8] = {0};

    header.Identifier           = 0x203;
    header.IdType              = FDCAN_STANDARD_ID;
    header.TxFrameType         = FDCAN_DATA_FRAME;
    header.DataLength          = FDCAN_DLC_BYTES_2;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch       = FDCAN_BRS_OFF;
    header.FDFormat            = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    header.MessageMarker       = 0;

    /* Send RPM as an unsigned 16-bit big-endian value. */
    data[0] = (uint8_t)(rpm >> 8);
    data[1] = (uint8_t)(rpm & 0xFFU);

    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U)
    {
        return HAL_BUSY;
    }

    return HAL_FDCAN_AddMessageToTxFifoQ(
        &hfdcan1,
        &header,
        data
    );

}

/*
 * CAN ID 0x204, big-endian:
 *   bytes 0-1: motor current, signed, 0.01 A
 *   bytes 2-3: input current, signed, 0.01 A
 *   byte  4:   duty, %
 *   byte  5:   stop_reason
 *   bytes 6-7: reserved for VM
 */
static HAL_StatusTypeDef CAN_SendCurrent(float motor_a, float input_a)
{
    FDCAN_TxHeaderTypeDef header = {0};
    uint8_t data[8] = {0};
    int16_t motor_ca = (int16_t)(motor_a * 100.0f);
    int16_t input_ca = (int16_t)(input_a * 100.0f);

    header.Identifier           = 0x204;
    header.IdType              = FDCAN_STANDARD_ID;
    header.TxFrameType         = FDCAN_DATA_FRAME;
    header.DataLength          = FDCAN_DLC_BYTES_8;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch       = FDCAN_BRS_OFF;
    header.FDFormat            = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    header.MessageMarker       = 0;

    data[0] = (uint8_t)((uint16_t)motor_ca >> 8);
    data[1] = (uint8_t)((uint16_t)motor_ca & 0xFFU);
    data[2] = (uint8_t)((uint16_t)input_ca >> 8);
    data[3] = (uint8_t)((uint16_t)input_ca & 0xFFU);
    data[4] = motor_duty;
    data[5] = stop_reason;

    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U)
    {
        return HAL_BUSY;
    }

    return HAL_FDCAN_AddMessageToTxFifoQ(
        &hfdcan1,
        &header,
        data
    );
}

/* Hall order seen turning the wheel forward */
static const uint8_t hall_seq[6] = {6U, 4U, 5U, 1U, 3U, 2U};
volatile uint8_t comm_offset = 4U;   /* try 0 to 5 */

/* Position of a Hall value in hall_seq, or 0xFF if it isn't valid. */
static uint8_t Hall_Index(uint8_t hall)
{
    for (uint8_t i = 0U; i < 6U; i++)
    {
        if (hall_seq[i] == hall)
        {
            return i;
        }
    }
    return 0xFFU;
}

/* Call through Motor_Commutate, which keeps interrupts off while it runs. */
static void Motor_CommutateStep(uint8_t hall)
{
    if ((motor_enabled == 0U) || (motor_fault_latched != 0U))
    {
        Motor_AllOff();
        return;
    }

    hall_state = hall;

    /* Break-before-make: first float all three phases. */
    Motor_AllOff();

    /* Zero throttle: leave everything floating so the motor coasts. */
    if (motor_pwm_compare == 0U)
    {
        return;
    }

    /* Find this Hall value's position, then apply the offset. */
    uint8_t step = 0xFFU;
    for (uint8_t i = 0U; i < 6U; i++)
    {
        if (hall_seq[i] == hall)
        {
            step = (uint8_t)((i + comm_offset) % 6U);
            break;
        }
    }

    switch (step)
    {
    case 0U: /* A+ / B- / C float */
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, motor_pwm_compare);
        HAL_GPIO_WritePin(DRV_INLA_PORT, DRV_INLA_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(DRV_INLB_PORT, DRV_INLB_PIN, GPIO_PIN_SET);
        phase_a_cmd = PHASE_PWM;
        phase_b_cmd = PHASE_LOW;
        phase_c_cmd = PHASE_FLOAT;
        break;

    case 1U: /* A+ / C- / B float */
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, motor_pwm_compare);
        HAL_GPIO_WritePin(DRV_INLA_PORT, DRV_INLA_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(DRV_INLC_PORT, DRV_INLC_PIN, GPIO_PIN_SET);
        phase_a_cmd = PHASE_PWM;
        phase_b_cmd = PHASE_FLOAT;
        phase_c_cmd = PHASE_LOW;
        break;

    case 2U: /* B+ / C- / A float */
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, motor_pwm_compare);
        HAL_GPIO_WritePin(DRV_INLB_PORT, DRV_INLB_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(DRV_INLC_PORT, DRV_INLC_PIN, GPIO_PIN_SET);
        phase_a_cmd = PHASE_FLOAT;
        phase_b_cmd = PHASE_PWM;
        phase_c_cmd = PHASE_LOW;
        break;

    case 3U: /* B+ / A- / C float */
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, motor_pwm_compare);
        HAL_GPIO_WritePin(DRV_INLA_PORT, DRV_INLA_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(DRV_INLB_PORT, DRV_INLB_PIN, GPIO_PIN_SET);
        phase_a_cmd = PHASE_LOW;
        phase_b_cmd = PHASE_PWM;
        phase_c_cmd = PHASE_FLOAT;
        break;

    case 4U: /* C+ / A- / B float */
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, motor_pwm_compare);
        HAL_GPIO_WritePin(DRV_INLA_PORT, DRV_INLA_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(DRV_INLC_PORT, DRV_INLC_PIN, GPIO_PIN_SET);
        phase_a_cmd = PHASE_LOW;
        phase_b_cmd = PHASE_FLOAT;
        phase_c_cmd = PHASE_PWM;
        break;

    case 5U: /* C+ / B- / A float */
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, motor_pwm_compare);
        HAL_GPIO_WritePin(DRV_INLB_PORT, DRV_INLB_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(DRV_INLC_PORT, DRV_INLC_PIN, GPIO_PIN_SET);
        phase_a_cmd = PHASE_FLOAT;
        phase_b_cmd = PHASE_LOW;
        phase_c_cmd = PHASE_PWM;
        break;

    default: /* 000 or 111 */
        Motor_AllOff();
        break;
    }
}

static void Motor_Commutate(uint8_t hall)
{
    /* The Hall interrupt and the main loop both commutate. Interrupts off
       stops one from landing halfway through the other's pin writes. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    Motor_CommutateStep(hall);
    __set_PRIMASK(primask);
}

/* ------------------------------------------------------------------------- */
/* DRV8353 and motor startup                                                 */
/* ------------------------------------------------------------------------- */

static uint8_t DRV8353_Init3xPWM(void)
{
    Motor_AllOff();

    /* SPI chip-select must idle high. Keep driver asleep while establishing
       safe MCU output states. */
    HAL_GPIO_WritePin(DRV_NCS_PORT, DRV_NCS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DRV_ENABLE_PORT, DRV_ENABLE_PIN, GPIO_PIN_RESET);
    HAL_Delay(2U);

    /* Wake DRV8353. Datasheet specifies SPI ready within 1 ms after ENABLE. */
    HAL_GPIO_WritePin(DRV_ENABLE_PORT, DRV_ENABLE_PIN, GPIO_PIN_SET);
    HAL_Delay(5U);

    /* READ DEFAULT REGISTERS BEFORE WRITING ANYTHING */
    drv_pre_ctrl = DRV8353_ReadReg(DRV_REG_CTRL);
    drv_pre_hs   = DRV8353_ReadReg(DRV_REG_GATE_HS);
    drv_pre_ls   = DRV8353_ReadReg(DRV_REG_GATE_LS);

    HAL_GPIO_WritePin(DRV_ENABLE_PORT, DRV_ENABLE_PIN, GPIO_PIN_SET);
    HAL_Delay(5U);

    /* Gate drive: 100 mA source / 200 mA sink on both high and low sides.
       With the TSM048NH10CR (Qgd = 7 nC) that gives about 70 ns turn-on and
       35 ns turn-off edges. Check a phase node on a scope before going higher.

       Reg 0x03: LOCK=011 (unlocked), IDRIVEP_HS=0010, IDRIVEN_HS=0010
       Reg 0x04: CBC=1, TDRIVE=11 (4 us), IDRIVEP_LS=0010, IDRIVEN_LS=0010
       Previous values were 0x0300 / 0x0700 (50 mA / 100 mA).
    */
    DRV8353_WriteReg(DRV_REG_GATE_HS, 0x0322U);
    DRV8353_WriteReg(DRV_REG_GATE_LS, 0x0722U);

    /* Reg 0x02: PWM_MODE[6:5] = 01b => 3x PWM. */
    DRV8353_WriteReg(DRV_REG_CTRL, DRV_CTRL_3X_PWM);

    /* Reg 0x05, MOSFET voltage (VDS) overcurrent:
       TRETRY=0, DEAD_TIME=01 (100 ns), OCP_MODE=01 (retry; with CBC=1 the
       MOSFETs switch off for the rest of that PWM cycle), OCP_DEG=10 (4 us),
       VDS_LVL=1001 (0.6 V, the DRV default). 0.3 V tripped on Q5 (phase C
       high side) under load with no shunt overcurrent: board copper and a
       hot MOSFET add to the measured voltage. The 50 A shunt trip (reg 0x06)
       is the real current backstop; VDS mainly catches shorts that bypass
       the shunts. */
    DRV8353_WriteReg(0x05U, 0x0169U);

    /* Reg 0x06: VREF/2 reference, gain 5 V/V (00b), sense OCP enabled,
       SEN_LVL=00 (0.25 V across 5 mOhm = 50 A). Was 0x0240 (gain 10 V/V). */
    DRV8353_WriteReg(0x06U, 0x0200U);

    /* Verify SPI communication and the selected PWM mode. */
    drv_ctrl_readback    = DRV8353_ReadReg(DRV_REG_CTRL);
    drv_gate_hs_readback = DRV8353_ReadReg(DRV_REG_GATE_HS);
    drv_gate_ls_readback = DRV8353_ReadReg(DRV_REG_GATE_LS);
    drv_ocp_readback     = DRV8353_ReadReg(0x05U);   /* expect 361 (0x169) */
    drv_csa_readback     = DRV8353_ReadReg(0x06U);   /* expect 512 (0x200) */

    if ((drv_ctrl_readback & 0x0060U) != DRV_CTRL_3X_PWM)
    {
        drv_spi_ok = 0U;
        Motor_AllOff();
        return 0U;
    }

    drv_spi_ok = 1U;
    return 1U;
}

static void Motor_Start(void)
{
    if ((drv_spi_ok == 0U) ||
        (HAL_GPIO_ReadPin(DRV_NFAULT_PORT, DRV_NFAULT_PIN) == GPIO_PIN_RESET))
    {
        motor_enabled = 0U;
        Motor_AllOff();
        return;
    }

    Motor_SetDutyPercent(MOTOR_START_DUTY_PERCENT);

    /* Start only TIM1 CH1/CH2/CH3. In 3x-PWM mode CH1N/CH2N/CH3N are NOT used. */
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK) Error_Handler();

    motor_fault_latched = 0U;
    motor_enabled = 1U;

    /* Critical startup step: commutate immediately from the PRESENT Hall state.
       Do not wait for the first Hall edge, because the rotor is stationary. */
    Motor_Commutate(Motor_ReadHallState());
}

static void Motor_Stop(void)
{
    motor_enabled = 0U;
    Motor_AllOff();
}

volatile uint8_t phase_test = 0U;   /* 0 = off, 1 to 6 = test */

static void Phase_TestRun(void)
{
    static uint8_t last = 0U;
    if (phase_test == last) return;
    last = phase_test;

    motor_enabled = 0U;
    Motor_AllOff();
    uint32_t full = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;

    switch (phase_test)
    {
    case 1U: __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, full); /* fall through */
    case 2U: HAL_GPIO_WritePin(DRV_INLA_PORT, DRV_INLA_PIN, GPIO_PIN_SET); break;
    case 3U: __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, full); /* fall through */
    case 4U: HAL_GPIO_WritePin(DRV_INLB_PORT, DRV_INLB_PIN, GPIO_PIN_SET); break;
    case 5U: __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, full); /* fall through */
    case 6U: HAL_GPIO_WritePin(DRV_INLC_PORT, DRV_INLC_PIN, GPIO_PIN_SET); break;
    default: break;
    }
}

static void CSA_Calibrate(void)
{
    uint32_t a = 0U, b = 0U;
    for (uint16_t i = 0U; i < 256U; i++)
    {
        HAL_Delay(1U);
        a += HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
        b += HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
    }
    adc1_zero = (float)a / 256.0f;
    adc2_zero = (float)b / 256.0f;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();


  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_FDCAN1_Init();
  MX_TIM1_Init();
  MX_SPI1_Init();
  MX_TIM2_Init();


  /* USER CODE BEGIN 2 */

  if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
  {
      Error_Handler();
  }

  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  {
      Error_Handler();
  }
  /* Set INLA/B/C (PA7/PB0/PF0) low before the driver wakes up. */
  MotorControl_ConfigureLowSideGPIO();

  /* Put nSCS in its inactive state before waking the driver. */
  HAL_GPIO_WritePin(DRV_NCS_PORT, DRV_NCS_PIN, GPIO_PIN_SET);

#if 1  /* both modes, so bench mode reads the pedal the same way */
  /* Pedal input PA5: weak internal pull-down (the HAL allows pull-down, not
     pull-up, on an analog pin). A broken or unplugged wiper then reads near
     0 V and trips the out-of-range check, instead of floating. */
  {
      GPIO_InitTypeDef pedal_gpio = {0};
      pedal_gpio.Pin = GPIO_PIN_5;
      pedal_gpio.Mode = GPIO_MODE_ANALOG;
      pedal_gpio.Pull = GPIO_PULLDOWN;
      HAL_GPIO_Init(GPIOA, &pedal_gpio);
  }
#endif

  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
  HAL_ADCEx_InjectedStart(&hadc1);

  /* Interrupt at the end of every injected (current) conversion, i.e.
     once per PWM cycle, for the fast current limit in ADC1_2_IRQHandler. */
  ADC1->ISR = ADC_ISR_JEOS;
  ADC1->IER |= ADC_IER_JEOSIE;
  HAL_NVIC_SetPriority(ADC1_2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(ADC1_2_IRQn);

  HAL_TIM_Base_Start(&htim1);

  if (DRV8353_Init3xPWM() != 0U)
  {
      CSA_Calibrate();
      Motor_Start();
  }
  else
  {
      Motor_Stop();
  }
  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);

  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  BspCOMInit.BaudRate   = 115200;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }

  uint32_t last_rpm_tx_ms = 0U;

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
/* Safety backup: poll nFAULT in case EXTI1 is not enabled yet. */

	  Phase_TestRun();

	  if ((HAL_GetTick() - last_rpm_tx_ms) >= 20U)
	  {
	      last_rpm_tx_ms = HAL_GetTick();

	      uint16_t rpm = Motor_GetRPM();
	      (void)CAN_SendRPM(rpm);
	  }

	  hall_debug = Motor_ReadHallState();

    if ((HAL_GPIO_ReadPin(DRV_NFAULT_PORT, DRV_NFAULT_PIN) == GPIO_PIN_RESET) &&
        (motor_fault_latched == 0U))
    {
        /* Read the fault registers BEFORE stopping. The DRV has already
           switched the MOSFETs off itself, and overcurrent faults in retry
           mode clear on the next PWM change, so stopping first erases them. */
        drv_fault1 = DRV8353_ReadReg(DRV_REG_FAULT1);
        drv_fault2 = DRV8353_ReadReg(DRV_REG_VGS2);

        stop_reason = 1U;
        motor_fault_latched = 1U;
        Motor_Stop();
    }

	  /* All phases floating while enabled: start commutating again. Checked
	     with interrupts off, and the Halls read fresh, so a Hall edge can't
	     slip in between the check and the commutation. */
	  {
	      uint32_t primask = __get_PRIMASK();
	      __disable_irq();
	      uint8_t hall_now = Motor_ReadHallState();
	      if ((motor_enabled != 0U) &&
	          (motor_fault_latched == 0U) &&
	          (hall_now >= 1U) &&
	          (hall_now <= 6U) &&
	          (phase_a_cmd == PHASE_FLOAT) &&
	          (phase_b_cmd == PHASE_FLOAT) &&
	          (phase_c_cmd == PHASE_FLOAT))
	      {
	          Motor_CommutateStep(hall_now);
	      }
	      __set_PRIMASK(primask);
	  }

	    /* Latest off-time samples, taken automatically by TIM1 */
	    adc1_raw = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
	    adc2_raw = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
	    /* The DRV8353 current amps are INVERTING (datasheet eq. 3:
	       I = (VREF/2 - SOx) / (gain x Rsense)), so current flowing down
	       through the shunt to GND pulls SOx BELOW the zero point.
	       Positive here = flowing down through the shunt. With the sign
	       flipped, the current limit never sees motoring current. */
	    phase_a_amps = (adc1_zero - (float)adc1_raw) * CSA_AMPS_PER_COUNT;
	    phase_b_amps = (adc2_zero - (float)adc2_raw) * CSA_AMPS_PER_COUNT;

	    /* Prefer PHASE_LOW (valid up to 100% duty) before falling back to
	       PHASE_PWM (valid during off-time below ~94% duty). Note: steps with
	       C = PHASE_LOW read ~0 A at >= 95% duty because SOC is not wired. */
	    {
	        float sampled_amps = 0.0f;
	        (void)Motor_SelectCurrent(phase_a_amps, phase_b_amps, &sampled_amps);
	        motor_amps = sampled_amps;
	    }

	    input_amps = motor_amps * ((float)motor_duty / 100.0f);

	    /* Average about 10 readings and send them over CAN every 100 ms. */
	    static uint32_t last_telem_tx_ms = 0U;
	    static float motor_sum = 0.0f;
	    static float input_sum = 0.0f;
	    static uint32_t telem_count = 0U;

	    motor_sum += motor_amps;
	    input_sum += input_amps;
	    telem_count++;

	    if ((HAL_GetTick() - last_telem_tx_ms) >= 100U)
	    {
	        last_telem_tx_ms = HAL_GetTick();

	        (void)CAN_SendCurrent(motor_sum / (float)telem_count,
	                              input_sum / (float)telem_count);

	        motor_sum = 0.0f;
	        input_sum = 0.0f;
	        telem_count = 0U;
	    }

    adc1_voltage =((float)adc1_raw * 3.3f) / 4095.0f;
    adc2_voltage = ((float)adc2_raw * 3.3f) / 4095.0f;

    if (adc1_raw < adc1_min)
        adc1_min = adc1_raw;

    if (adc1_raw > adc1_max)
        adc1_max = adc1_raw;

    if (adc2_raw < adc2_min)
        adc2_min = adc2_raw;

    if (adc2_raw > adc2_max)
        adc2_max = adc2_raw;
    /* Speed and driving direction, used by Throttle_Apply. */
    motor_rpm = Motor_GetRPM();
    Throttle_Learn(motor_rpm);

#if BENCH_NO_PEDAL
    /* The pedal doesn't drive the motor in bench mode, but read it anyway
       so you can see whether the motor running disturbs the pedal signal
       (watch pedal_raw / pedal_check with the pedal held still). */
    {
        uint16_t pedal_sample = Pedal_ReadMedian();
        if (pedal_sample != 0xFFFFU)
        {
            pedal_raw = pedal_sample;
            pedal_check = Pedal_ToDuty(pedal_sample);
        }
    }

    /* Take the requested duty from bench_duty. */
    pedal_duty = (bench_duty > PEDAL_MAX_DUTY) ? PEDAL_MAX_DUTY : bench_duty;
    motor_duty = Throttle_Apply(pedal_duty, motor_rpm);
    Motor_UpdateThrottle(motor_duty);
#else
    uint16_t pedal_sample = Pedal_ReadMedian();

    if (pedal_sample != 0xFFFFU)
    {
        pedal_raw = pedal_sample;
        pedal_voltage = ((float)pedal_raw * 3.3f) / 4095.0f;
        /* Smooth out ADC and motor noise (about 45 ms time constant). */
        static uint8_t filt_started = 0U;
        if (filt_started == 0U)
        {
            pedal_filt = (float)pedal_raw;
            filt_started = 1U;
        }
        else
        {
            pedal_filt += 0.25f * ((float)pedal_raw - pedal_filt);
        }

        /* 1% of hysteresis going down, so a steady foot doesn't flicker
           between two duties. Releasing fully always reaches 0. */
        uint8_t new_duty = Pedal_ToDuty((uint16_t)pedal_filt);
        if ((new_duty > pedal_duty) || (new_duty == 0U) ||
            ((uint8_t)(new_duty + 1U) < pedal_duty))
        {
            pedal_duty = new_duty;
        }

        /* Below 350 for 3 loops in a row: wiper shorted to GND, 3.3 V wire
           broken, or (with the pull-down) wiper wire broken or pedal
           unplugged. 3 loops so a single noise spike can't stop the car. */
        static uint8_t pedal_low_loops = 0U;
        if (pedal_raw < 350U)
        {
            if (pedal_low_loops < 255U)
            {
                pedal_low_loops++;
            }
        }
        else
        {
            pedal_low_loops = 0U;
        }

        if (pedal_low_loops >= 3U)
        {
            /* Stop once when the fault first happens. Stopping every loop
               would also cancel phase_test while the pedal is unplugged. */
            if (motor_fault_latched == 0U)
            {
                stop_reason = 2U;
                motor_fault_latched = 1U;
                Motor_Stop();
            }
        }
        else
        {
            /* After power-up, don't drive until the pedal has read released
               for about 0.2 s, so a pressed pedal can't start the car. */
            static uint8_t pedal_idle_loops = 0U;
            if (pedal_armed == 0U)
            {
                pedal_idle_loops = (pedal_duty == 0U) ? (uint8_t)(pedal_idle_loops + 1U) : 0U;
                if (pedal_idle_loops >= PEDAL_ARM_LOOPS)
                {
                    pedal_armed = 1U;
                }
            }

            uint8_t request = (pedal_armed != 0U) ? pedal_duty : 0U;
            motor_duty = Throttle_Apply(request, motor_rpm);
            Motor_UpdateThrottle(motor_duty);
        }
    }
    else
    {
        /* No pedal reading this loop: coast rather than hold the last duty. */
        motor_duty = Throttle_Apply(0U, motor_rpm);
        Motor_UpdateThrottle(motor_duty);
    }
#endif


    HAL_Delay(10);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  ADC_InjectionConfTypeDef inj = {0};
  inj.InjectedChannel = ADC_CHANNEL_1;
  inj.InjectedRank = ADC_INJECTED_RANK_1;
  inj.InjectedSamplingTime = ADC_SAMPLETIME_12CYCLES_5;
  inj.InjectedSingleDiff = ADC_SINGLE_ENDED;
  inj.InjectedOffsetNumber = ADC_OFFSET_NONE;
  inj.InjectedNbrOfConversion = 2;
  inj.InjectedDiscontinuousConvMode = DISABLE;
  inj.AutoInjectedConv = DISABLE;
  inj.QueueInjectedContext = DISABLE;
  inj.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T1_TRGO2;
  inj.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  inj.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &inj) != HAL_OK) Error_Handler();
  inj.InjectedChannel = ADC_CHANNEL_2;
  inj.InjectedRank = ADC_INJECTED_RANK_2;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &inj) != HAL_OK) Error_Handler();

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.GainCompensation = 0;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_13;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_92CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = ENABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 20;
  hfdcan1.Init.NominalSyncJumpWidth = 3;
  hfdcan1.Init.NominalTimeSeg1 = 13;
  hfdcan1.Init.NominalTimeSeg2 = 3;
  hfdcan1.Init.DataPrescaler = 1;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 1;
  hfdcan1.Init.DataTimeSeg2 = 1;
  hfdcan1.Init.StdFiltersNbr = 0;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_16BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_128;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = MOTOR_PWM_ARR;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* Current-sense trigger at 95% of the period, taken from the timer's actual
     period so it stays inside the period even if CubeMX regenerates TIM1. */
  sConfigOC.OCMode = TIM_OCMODE_PWM2;
  sConfigOC.Pulse = (__HAL_TIM_GET_AUTORELOAD(&htim1) * 95U) / 100U;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK) Error_Handler();
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_OC4REF;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK) Error_Handler();

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 169;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4|GPIO_PIN_6|GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);

  /*Configure GPIO pin : PF0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pin : PF1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pins : PA4 PA6 PA7 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_6|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PA15 */
  GPIO_InitStruct.Pin = GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB6 PB7 */
  GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    last_exti_pin = GPIO_Pin;

    if (GPIO_Pin == DRV_NFAULT_PIN)
    {
    	stop_reason = 1U;
    	motor_fault_latched = 1U;
    	Motor_Stop();
        return;
    }

    if (GPIO_Pin == HALL_H1_PIN)
    {
        hall1_irq_count++;
    }

    if (GPIO_Pin == HALL_H2_PIN)
    {
        hall2_irq_count++;
    }

    if (GPIO_Pin == HALL_H3_PIN)
    {
        hall3_irq_count++;
    }

    if ((GPIO_Pin == HALL_H1_PIN) ||
        (GPIO_Pin == HALL_H2_PIN) ||
        (GPIO_Pin == HALL_H3_PIN))
    {
        uint8_t new_hall_state = Motor_ReadHallState();

        /* Record the time between valid Hall transitions for RPM. */
        if ((new_hall_state >= 1U) &&
            (new_hall_state <= 6U) &&
            (new_hall_state != hall_state))
        {
            /* Times of the last 6 edges (one electrical turn). Averaging
               over all 6 cancels out uneven Hall sensor spacing. */
            static uint32_t edge_times[6] = {0};
            static uint8_t  edge_idx = 0U;
            static uint8_t  edge_count = 0U;

            uint32_t now_us = __HAL_TIM_GET_COUNTER(&htim2);
            uint32_t now_ms = HAL_GetTick();

            /* Direction: one step along hall_seq is forward, one step back is backward. */
            uint8_t prev_i = Hall_Index(hall_state);
            uint8_t new_i  = Hall_Index(new_hall_state);
            if ((prev_i < 6U) && (new_i < 6U))
            {
                if (new_i == (uint8_t)((prev_i + 1U) % 6U))
                {
                    hall_dir = 1;
                }
                else if (new_i == (uint8_t)((prev_i + 5U) % 6U))
                {
                    hall_dir = -1;
                }
            }

            /* After a stop, start the speed measurement over. */
            if ((now_ms - last_hall_tick_ms) > 500U)
            {
                edge_count = 0U;
                hall_period_us = 0U;
            }

            uint32_t oldest_us = edge_times[edge_idx];
            edge_times[edge_idx] = now_us;
            edge_idx = (uint8_t)((edge_idx + 1U) % 6U);

            if (edge_count < 6U)
            {
                /* Fewer than 6 edges so far: use the last interval. */
                if (edge_count > 0U)
                {
                    hall_period_us = now_us - last_hall_time_us;
                }
                edge_count++;
            }
            else
            {
                hall_period_us = (now_us - oldest_us) / 6U;
            }

            last_hall_time_us = now_us;
            last_hall_tick_ms = now_ms;
            hall_state = new_hall_state;
        }

        if ((motor_enabled != 0U) &&
            (motor_fault_latched == 0U))
        {
            Motor_Commutate(new_hall_state);
        }
    }
}

/* Fast current limit. Runs once per PWM cycle (20 kHz), right after the
   current samples taken at 95% of the cycle. Register access only, to keep
   it short. TIM1's compare registers are preloaded, so a value written here
   takes effect cleanly at the start of the next PWM cycle.
   Same priority as the Hall interrupt, so neither can interrupt the other;
   the main loop's commutation and throttle updates run with interrupts off. */
void ADC1_2_IRQHandler(void)
{
    if ((ADC1->ISR & ADC_ISR_JEOS) == 0U)
    {
        return;
    }
    ADC1->ISR = ADC_ISR_JEOS;                   /* clear the flag */

    if ((motor_enabled == 0U) || (motor_fault_latched != 0U))
    {
        return;
    }

    /* Inverting amps: positive = flowing down through the shunt. */
    float ia = (adc1_zero - (float)ADC1->JDR1) * CSA_AMPS_PER_COUNT;
    float ib = (adc2_zero - (float)ADC1->JDR2) * CSA_AMPS_PER_COUNT;
    float i = 0.0f;

    /* Same choice as motor_amps: positive while driving, negative braking. */
    if (Motor_SelectCurrent(ia, ib, &i) == 0U)
    {
        return;                                 /* coasting: nothing to limit */
    }

    if (i > motor_amps_peak)
    {
        motor_amps_peak = i;
    }

    uint32_t ch = (phase_a_cmd == PHASE_PWM) ? TIM_CHANNEL_1 :
                  (phase_b_cmd == PHASE_PWM) ? TIM_CHANNEL_2 : TIM_CHANNEL_3;

    if (i > FAST_LIMIT_A)
    {
        /* Skip the next cycle's on-time so the current stops rising. */
        __HAL_TIM_SET_COMPARE(&htim1, ch, 0U);
        fast_limit_hits++;
    }
    else if (i < -FAST_LIMIT_A)
    {
        /* Braking spike: float everything so the braking stops. The main
           loop re-commutates and the braking limit raises the duty. */
        Motor_AllOff();
        fast_brake_hits++;
    }
    else
    {
        /* Normal: the commanded duty (restores it after a skipped cycle). */
        __HAL_TIM_SET_COMPARE(&htim1, ch, motor_pwm_compare);
    }
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/**
  * @}
  */

/**
  * @}
  */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
