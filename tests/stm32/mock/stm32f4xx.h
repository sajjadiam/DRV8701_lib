/* Minimal register model for host tests only. Not an MCU device header. */
#ifndef STM32F4XX_H
#define STM32F4XX_H

#include <stdint.h>

typedef struct {
    uint32_t MODER, OTYPER, PUPDR, IDR, BSRR, AFR[2];
} GPIO_TypeDef;
typedef struct {
    uint32_t PSC, ARR, EGR, SR, CR1, CCMR1, CCER, CNT, CCR1;
} TIM_TypeDef;
typedef struct {
    uint32_t AHB1ENR, APB1ENR, APB2ENR, APB1RSTR;
} RCC_TypeDef;
typedef struct {
    uint32_t IMR, EMR, RTSR, FTSR, PR;
} EXTI_TypeDef;
typedef struct {
    uint32_t EXTICR[4];
} SYSCFG_TypeDef;

extern GPIO_TypeDef gpio_a, gpio_b;
extern TIM_TypeDef tim_2, tim_3;
extern RCC_TypeDef rcc;
extern EXTI_TypeDef exti;
extern SYSCFG_TypeDef syscfg;
extern uint32_t primask;
extern uint32_t irq_enabled;

#define GPIOA (&gpio_a)
#define GPIOB (&gpio_b)
#define TIM2 (&tim_2)
#define TIM3 (&tim_3)
#define RCC (&rcc)
#define EXTI (&exti)
#define SYSCFG (&syscfg)
#define RCC_AHB1ENR_GPIOAEN UINT32_C(1)
#define RCC_AHB1ENR_GPIOBEN UINT32_C(2)
#define RCC_APB1ENR_TIM2EN UINT32_C(1)
#define RCC_APB1ENR_TIM3EN UINT32_C(2)
#define RCC_APB1RSTR_TIM2RST UINT32_C(1)
#define RCC_APB1RSTR_TIM3RST UINT32_C(2)
#define RCC_APB2ENR_SYSCFGEN UINT32_C(0x4000)
#define TIM_CR1_CEN UINT32_C(1)
#define TIM_EGR_UG UINT32_C(1)
#define TIM_CCER_CC1E UINT32_C(1)
#define __NVIC_PRIO_BITS 4U
#define EXTI1_IRQn 7

/* Model only the saved interrupt mask, not actual exception delivery. */
static inline uint32_t __get_PRIMASK(void) { return primask; }
static inline void __disable_irq(void) { primask = 1U; }
static inline void __set_PRIMASK(uint32_t state) { primask = state; }
static inline void __DMB(void) {}
static inline void __DSB(void) {}
static inline void NVIC_ClearPendingIRQ(int irq) { (void)irq; }
static inline void NVIC_SetPriority(int irq, uint32_t priority)
{
    (void)irq;
    (void)priority;
}
static inline void NVIC_EnableIRQ(int irq) { (void)irq; irq_enabled = 1U; }
static inline void NVIC_DisableIRQ(int irq) { (void)irq; irq_enabled = 0U; }

#endif
