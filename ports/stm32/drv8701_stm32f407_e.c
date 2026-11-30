/** @file drv8701_stm32f407_e.c @brief STM32F407 PH/EN reference adapter. */

#include "drv8701_stm32f407_e.h"

#include <stddef.h>
#include "stm32f4xx.h"

/* =========================================================================
 * Dedicated resources and timer modes (ST RM0090: GPIO, EXTI, TIM2–TIM5)
 * ========================================================================= */

#define DRV8701_STM32_PH UINT32_C(0x20)
#define DRV8701_STM32_EN UINT32_C(0x40)
#define DRV8701_STM32_SLEEP UINT32_C(0x01)
#define DRV8701_STM32_FAULT UINT32_C(0x02)
#define DRV8701_STM32_US_HZ UINT32_C(1000000)
#define DRV8701_STM32_OC_LOW (UINT32_C(4) << 4U)
#define DRV8701_STM32_OC_HIGH (UINT32_C(5) << 4U)
#define DRV8701_STM32_OC_PWM1 (UINT32_C(6) << 4U)

/* =========================================================================
 * Shared port synchronization and safe GPIO helpers
 * ========================================================================= */

/* Preserve PRIMASK rather than enabling interrupts unconditionally on exit. */
static drv8701_critical_token_t drv8701_stm32_enter(void *context)
{
    (void)context;
    const uint32_t previous = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return (drv8701_critical_token_t)previous;
}

/* Restore the caller's exact interrupt-mask state, including nested use. */
static void drv8701_stm32_exit(void *context, drv8701_critical_token_t token)
{
    (void)context;
    __DMB();
    __set_PRIMASK((uint32_t)token);
}

/* Change only the selected GPIO mode field. */
static void drv8701_stm32_mode(GPIO_TypeDef *gpio, uint32_t pin, uint32_t mode)
{
    const uint32_t shift = pin * 2U;
    gpio->MODER = (gpio->MODER & ~(UINT32_C(3) << shift)) | (mode << shift);
}

/* Force EN low independently of CNT/CCR before changing the direction. */
static void drv8701_stm32_en_low(drv8701_stm32f407_e_t *board)
{
    TIM3->CCMR1 = DRV8701_STM32_OC_LOW;
    TIM3->CR1 &= ~TIM_CR1_CEN;
    board->en_low = true;
    __DSB();
}

/* Establish the dominant inhibit before touching other output configuration. */
static drv8701_port_status_t drv8701_stm32_disable(void *context)
{
    drv8701_stm32f407_e_t *board = context;
    if (board == NULL || !board->claimed) {
        return DRV8701_PORT_ERROR;
    }

    const drv8701_critical_token_t token = drv8701_stm32_enter(context);
    board->inhibited = true;
    GPIOB->BSRR = DRV8701_STM32_SLEEP << 16U;
    __DSB();
    drv8701_stm32_en_low(board);
    EXTI->IMR &= ~DRV8701_STM32_FAULT;
    EXTI->PR = DRV8701_STM32_FAULT;
    NVIC_ClearPendingIRQ(EXTI1_IRQn);
    const bool low = (GPIOB->IDR & DRV8701_STM32_SLEEP) == 0U &&
                     (GPIOA->IDR & DRV8701_STM32_EN) == 0U;
    drv8701_stm32_exit(context, token);
    return low ? DRV8701_PORT_OK : DRV8701_PORT_ERROR;
}

/* =========================================================================
 * Port initialization and resource release
 * ========================================================================= */

/* Enable only the required clocks and reset the exclusively owned timers. */
static void drv8701_stm32_clocks(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB1ENR;
    (void)RCC->APB2ENR;
    RCC->APB1RSTR |= RCC_APB1RSTR_TIM2RST | RCC_APB1RSTR_TIM3RST;
    RCC->APB1RSTR &= ~(RCC_APB1RSTR_TIM2RST | RCC_APB1RSTR_TIM3RST);
    __DSB();
}

/* Preload inactive GPIO levels before enabling push-pull output drivers. */
static void drv8701_stm32_gpio(void)
{
    GPIOB->BSRR = DRV8701_STM32_SLEEP << 16U;
    GPIOA->BSRR = (DRV8701_STM32_PH | DRV8701_STM32_EN) << 16U;

    GPIOA->OTYPER &= ~(DRV8701_STM32_PH | DRV8701_STM32_EN);
    GPIOB->OTYPER &= ~DRV8701_STM32_SLEEP;
    GPIOA->PUPDR &= ~((UINT32_C(3) << 10U) | (UINT32_C(3) << 12U));
    GPIOB->PUPDR &= ~UINT32_C(0x0F);
    drv8701_stm32_mode(GPIOB, 0U, 1U);
    drv8701_stm32_mode(GPIOB, 1U, 0U);
    drv8701_stm32_mode(GPIOA, 5U, 1U);
    drv8701_stm32_mode(GPIOA, 6U, 1U);
}

/* Start the dedicated wrapping microsecond clock; prepare EN before selecting AF2. */
static void drv8701_stm32_timers(drv8701_stm32f407_e_t *board)
{
    TIM2->PSC = (board->hardware.timer_clock_hz / DRV8701_STM32_US_HZ) - 1U;
    TIM2->ARR = UINT32_MAX;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0U;
    TIM2->CR1 = TIM_CR1_CEN;

    TIM3->CCMR1 = DRV8701_STM32_OC_LOW;
    TIM3->CCER = TIM_CCER_CC1E;
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(UINT32_C(15) << 24U)) |
                   (UINT32_C(2) << 24U);
    drv8701_stm32_mode(GPIOA, 6U, 2U);
    board->en_low = true;
    board->phase_high = false;
}

/* Arm the dedicated vector but keep the fault line masked until wake. */
static void drv8701_stm32_exti(const drv8701_stm32f407_e_t *board)
{
    EXTI->IMR &= ~DRV8701_STM32_FAULT;
    EXTI->EMR &= ~DRV8701_STM32_FAULT;
    SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~(UINT32_C(15) << 4U)) |
                        (UINT32_C(1) << 4U);
    EXTI->RTSR &= ~DRV8701_STM32_FAULT;
    EXTI->FTSR |= DRV8701_STM32_FAULT;
    EXTI->PR = DRV8701_STM32_FAULT;
    NVIC_ClearPendingIRQ(EXTI1_IRQn);
    NVIC_SetPriority(EXTI1_IRQn, board->hardware.fault_irq_priority);
    NVIC_EnableIRQ(EXTI1_IRQn);
}

/* Acquire the fixed resources with nSLEEP and EN inactive. */
static drv8701_port_status_t drv8701_stm32_claim(void *context)
{
    drv8701_stm32f407_e_t *board = context;
    if (board == NULL || board->claimed || board->driver == NULL) {
        return DRV8701_PORT_ERROR;
    }

    const drv8701_critical_token_t token = drv8701_stm32_enter(context);
    drv8701_stm32_clocks();
    drv8701_stm32_gpio();
    drv8701_stm32_timers(board);
    drv8701_stm32_exti(board);
    board->inhibited = true;
    board->claimed = true;
    drv8701_stm32_exit(context, token);
    return DRV8701_PORT_OK;
}

/* Release producers while retaining inactive GPIO and timer output levels. */
static drv8701_port_status_t drv8701_stm32_release(void *context)
{
    drv8701_stm32f407_e_t *board = context;
    if (board == NULL || !board->claimed) {
        return DRV8701_PORT_ERROR;
    }
    if (drv8701_stm32_disable(context) != DRV8701_PORT_OK) {
        return DRV8701_PORT_ERROR;
    }

    const drv8701_critical_token_t token = drv8701_stm32_enter(context);
    NVIC_DisableIRQ(EXTI1_IRQn);
    EXTI->IMR &= ~DRV8701_STM32_FAULT;
    EXTI->FTSR &= ~DRV8701_STM32_FAULT;
    EXTI->PR = DRV8701_STM32_FAULT;
    NVIC_ClearPendingIRQ(EXTI1_IRQn);
    TIM2->CR1 &= ~TIM_CR1_CEN;
    board->driver = NULL;
    board->claimed = false;
    drv8701_stm32_exit(context, token);
    return DRV8701_PORT_OK;
}

/* =========================================================================
 * Port sleep and PH/EN encoding
 * ========================================================================= */

/* Release the inhibit only with EN confirmed low and no stale EXTI request. */
static drv8701_port_status_t drv8701_stm32_sleep(void *context, bool awake)
{
    drv8701_stm32f407_e_t *board = context;
    if (!awake) {
        return drv8701_stm32_disable(context);
    }
    if (board == NULL || !board->claimed) {
        return DRV8701_PORT_ERROR;
    }

    const drv8701_critical_token_t token = drv8701_stm32_enter(context);
    if (!board->inhibited || !board->en_low || (GPIOA->IDR & DRV8701_STM32_EN) != 0U) {
        drv8701_stm32_exit(context, token);
        return DRV8701_PORT_ERROR;
    }
    EXTI->PR = DRV8701_STM32_FAULT;
    NVIC_ClearPendingIRQ(EXTI1_IRQn);
    EXTI->IMR |= DRV8701_STM32_FAULT;
    GPIOB->BSRR = DRV8701_STM32_SLEEP;
    __DSB();
    board->inhibited = false;
    drv8701_stm32_exit(context, token);
    return DRV8701_PORT_OK;
}

/* Reject incompatible waveforms, including high PH in the E half bridge. */
static bool drv8701_stm32_output_valid(
    const drv8701_stm32f407_e_t *board,
    const drv8701_bridge_output_t *output
)
{
    if (output == NULL || output->frequency_hz < DRV8701_STM32F407_E_PWM_MIN_HZ ||
        output->frequency_hz > DRV8701_STM32F407_E_PWM_MAX_HZ ||
        output->duty > DRV8701_DUTY_MAX) {
        return false;
    }
    if (output->pin1 != DRV8701_PIN_LOW && output->pin1 != DRV8701_PIN_HIGH) {
        return false;
    }
    if (board->topology == DRV8701_TOPOLOGY_HALF_BRIDGE && output->pin1 != DRV8701_PIN_LOW) {
        return false;
    }
    if (output->duty == 0U) {
        return output->pin2 == DRV8701_PIN_LOW;
    }
    if (output->duty == DRV8701_DUTY_MAX) {
        return output->pin2 == DRV8701_PIN_HIGH;
    }
    return output->pin2 == DRV8701_PIN_PWM_ACTIVE_HIGH;
}

/* Round the period to the nearest timer count within the 16-bit ARR range. */
static uint32_t drv8701_stm32_period(uint32_t clock, uint32_t hz)
{
    return (clock + (hz / 2U)) / hz;
}

/* Preserve both intervals for intermediate duty values despite quantization. */
static uint32_t drv8701_stm32_compare(uint32_t period, uint16_t duty)
{
    const uint32_t compare = (period * (uint32_t)duty + DRV8701_DUTY_MAX / 2U) /
                             DRV8701_DUTY_MAX;
    if (compare == 0U) {
        return 1U;
    }
    return compare >= period ? period - 1U : compare;
}

/* Restart the dedicated PWM phase from a neutral output; no deferred write. */
static void drv8701_stm32_pwm(
    drv8701_stm32f407_e_t *board,
    const drv8701_bridge_output_t *output
)
{
    const uint32_t period = drv8701_stm32_period(board->hardware.timer_clock_hz,
                                                output->frequency_hz);
    TIM3->ARR = period - 1U;
    TIM3->CNT = 0U;
    if (output->pin2 == DRV8701_PIN_LOW) {
        TIM3->CCR1 = 0U;
        return;
    }
    if (output->pin2 == DRV8701_PIN_HIGH) {
        TIM3->CCR1 = period;
        TIM3->CCMR1 = DRV8701_STM32_OC_HIGH;
    } else {
        TIM3->CCR1 = drv8701_stm32_compare(period, output->duty);
        TIM3->EGR = TIM_EGR_UG;
        TIM3->SR = 0U;
        TIM3->CCMR1 = DRV8701_STM32_OC_PWM1;
        TIM3->CR1 = TIM_CR1_CEN;
    }
    board->en_low = false;
}

/* Confirm neutral EN before writing a changed direction; never wait for a pin. */
static bool drv8701_stm32_phase(drv8701_stm32f407_e_t *board, bool high)
{
    if (board->phase_high == high) {
        return true;
    }
    if ((GPIOA->IDR & DRV8701_STM32_EN) != 0U) {
        return false;
    }
    GPIOA->BSRR = high ? DRV8701_STM32_PH : (DRV8701_STM32_PH << 16U);
    __DSB();
    board->phase_high = high;
    return true;
}

/* Coherently apply an E waveform; an inhibited port never accepts active EN. */
static drv8701_port_status_t drv8701_stm32_apply(
    void *context,
    const drv8701_bridge_output_t *output
)
{
    drv8701_stm32f407_e_t *board = context;
    if (board == NULL || !board->claimed || !drv8701_stm32_output_valid(board, output)) {
        return DRV8701_PORT_ERROR;
    }

    const drv8701_critical_token_t token = drv8701_stm32_enter(context);
    const bool phase = output->pin1 == DRV8701_PIN_HIGH;
    if ((board->inhibited && output->duty != 0U) ||
        (!board->en_low && phase != board->phase_high && output->duty != 0U)) {
        drv8701_stm32_exit(context, token);
        return DRV8701_PORT_ERROR;
    }
    drv8701_stm32_en_low(board);
    if (!drv8701_stm32_phase(board, phase)) {
        drv8701_stm32_exit(context, token);
        return DRV8701_PORT_ERROR;
    }

    drv8701_stm32_pwm(board, output);
    drv8701_stm32_exit(context, token);
    return DRV8701_PORT_OK;
}

/* =========================================================================
 * Port diagnostics and clock
 * ========================================================================= */

/* Normalize the active-low, externally pulled-up nFAULT input. */
static drv8701_port_status_t drv8701_stm32_fault(void *context, bool *active)
{
    const drv8701_stm32f407_e_t *board = context;
    if (board == NULL || !board->claimed || active == NULL) {
        return DRV8701_PORT_ERROR;
    }
    *active = (GPIOB->IDR & DRV8701_STM32_FAULT) == 0U;
    return DRV8701_PORT_OK;
}

/* Read the free-running TIM2 counter without a software rollover extension. */
static uint32_t drv8701_stm32_now(void *context)
{
    (void)context;
    return TIM2->CNT;
}

/* =========================================================================
 * Public port API 01: drv8701_stm32f407_e_init
 * ========================================================================= */

/* Build the immutable core descriptor without advertising absent features. */
static drv8701_port_t drv8701_stm32_descriptor(drv8701_stm32f407_e_t *board)
{
    return (drv8701_port_t){
        .context = board,
        .ops = {
            .init = drv8701_stm32_claim,
            .deinit = drv8701_stm32_release,
            .set_sleep = drv8701_stm32_sleep,
            .apply_bridge = drv8701_stm32_apply,
            .force_disable = drv8701_stm32_disable,
            .read_fault = drv8701_stm32_fault,
            .get_time_us = drv8701_stm32_now,
            .critical_enter = drv8701_stm32_enter,
            .critical_exit = drv8701_stm32_exit
        },
        .capabilities = DRV8701_CAP_FAULT_INPUT | DRV8701_CAP_PWM_PIN2,
        .min_pwm_hz = DRV8701_STM32F407_E_PWM_MIN_HZ,
        .max_pwm_hz = DRV8701_STM32F407_E_PWM_MAX_HZ
    };
}

/* Reject invalid timer clocks and logical CMSIS interrupt priorities. */
static bool drv8701_stm32_hardware_valid(const drv8701_stm32f407_e_config_t *hardware)
{
    return hardware->timer_clock_hz >= UINT32_C(10000000) &&
           hardware->timer_clock_hz <= UINT32_C(84000000) &&
           hardware->timer_clock_hz % DRV8701_STM32_US_HZ == 0U &&
           hardware->fault_irq_priority < (UINT32_C(1) << __NVIC_PRIO_BITS);
}

drv8701_status_t drv8701_stm32f407_e_init(
    drv8701_stm32f407_e_t *board,
    drv8701_handle_t *handle,
    const drv8701_config_t *config,
    const drv8701_stm32f407_e_config_t *hardware
)
{
    if (board == NULL || handle == NULL || config == NULL || hardware == NULL) {
        return DRV8701_ERROR_INVALID_ARG;
    }
    if (board->claimed || board->driver != NULL) {
        return DRV8701_ERROR_INVALID_STATE;
    }
    if (config->model != DRV8701_MODEL_E || config->pwm.mode != DRV8701_PWM_DRIVE_BRAKE) {
        return DRV8701_ERROR_UNSUPPORTED;
    }
    if (!drv8701_stm32_hardware_valid(hardware)) {
        return DRV8701_ERROR_OUT_OF_RANGE;
    }

    board->driver = handle;
    board->hardware = *hardware;
    board->topology = config->topology;
    board->port = drv8701_stm32_descriptor(board);
    drv8701_config_t bound = *config;
    bound.port = &board->port;
    const drv8701_status_t status = drv8701_init(handle, &bound);
    if (!board->claimed) {
        board->driver = NULL;
    }
    return status;
}

/* =========================================================================
 * Public port API 02: drv8701_stm32f407_e_fault_irq
 * ========================================================================= */

void drv8701_stm32f407_e_fault_irq(drv8701_stm32f407_e_t *board)
{
    if (board == NULL || !board->claimed || board->driver == NULL ||
        (EXTI->PR & DRV8701_STM32_FAULT) == 0U) {
        return;
    }

    const bool enabled = (EXTI->IMR & DRV8701_STM32_FAULT) != 0U;
    EXTI->PR = DRV8701_STM32_FAULT;
    __DSB();
    if (enabled) {
        /* Falling-only EXTI retains evidence even if nFAULT is already high. */
        drv8701_on_fault(board->driver, true, TIM2->CNT);
    }
}
