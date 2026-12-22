#include "main.h"
#include "z_pulse_hw.h"

static bool configured, clock_on;

uint32_t z_hw_lock(void)
{
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  return mask;
}

void z_hw_unlock(uint32_t mask)
{
  __set_PRIMASK(mask);
}

static void step_gpio(bool alternate)
{
  GPIO_InitTypeDef pin = {0};
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);
  pin.Pin = GPIO_PIN_6;
  pin.Mode = alternate ? GPIO_MODE_AF_PP : GPIO_MODE_OUTPUT_PP;
  pin.Pull = GPIO_PULLDOWN;
  pin.Speed = GPIO_SPEED_FREQ_LOW;
  pin.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOA, &pin);
}

void z_hw_hold_step_low(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
  step_gpio(false);
}

bool z_hw_init(void)
{
  configured = false;
  // CubeMX owns the base clock, PWM settings, AF and DIR configuration.
  // Refuse to run if a future regeneration no longer matches this pulse driver.
  clock_on = __HAL_RCC_TIM3_IS_CLK_ENABLED();
  bool pins_ok = ((GPIOA->MODER >> 12) & 3U) == 2U &&
                 ((GPIOA->AFR[0] >> 24) & 15U) == GPIO_AF2_TIM3 &&
                 ((GPIOA->PUPDR >> 12) & 3U) == 2U &&
                 !(GPIOA->OTYPER & GPIO_PIN_6) &&
                 ((GPIOB->MODER >> 4) & 3U) == 1U && !(GPIOB->OTYPER & GPIO_PIN_2);
  z_hw_hold_step_low();
  if (!clock_on || !pins_ok) return false;
  uint32_t hz = HAL_RCC_GetPCLK1Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE1) >= RCC_CFGR_PPRE1_DIV2) hz *= 2U;
  uint32_t div = hz / Z_TIMER_TICK_HZ;
  if (hz % Z_TIMER_TICK_HZ || !div || div > 65536U) return false;
  if (TIM3->PSC != div - 1U || TIM3->ARR != Z_TIMER_PERIOD - 1U ||
      TIM3->CCR1 != Z_TIMER_EDGE || TIM3->CCER != 0U ||
      (TIM3->CR1 & (TIM_CR1_CEN | TIM_CR1_DIR | TIM_CR1_CMS | TIM_CR1_UDIS |
                    TIM_CR1_CKD | TIM_CR1_DITHEN | TIM_CR1_UIFREMAP)) ||
      (TIM3->SMCR & (TIM_SMCR_SMS | TIM_SMCR_ECE)) ||
      (TIM3->CCMR1 & (TIM_CCMR1_CC1S | TIM_CCMR1_OC1M | TIM_CCMR1_OC1FE | TIM_CCMR1_OC1CE)) != TIM_OCMODE_PWM2)
    return false;

  // Up-count PWM2: inactive below CCR1; one update ends the pulse and clears CEN.
  TIM3->DIER = 0;
  TIM3->CR1 |= TIM_CR1_OPM | TIM_CR1_URS;
  __HAL_DBGMCU_UNFREEZE_TIM3();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);
  TIM3->CNT = 0;
  TIM3->EGR = TIM_EGR_UG;
  TIM3->SR = 0;
  TIM3->CCER = TIM_CCER_CC1E;
  step_gpio(true);
  configured = true;
  HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);
  TIM3->DIER = TIM_DIER_UIE;
  return z_hw_idle();
}

void z_hw_idle_evidence(bool *timer_stopped, bool *step_low)
{
  *timer_stopped = !clock_on || !(TIM3->CR1 & TIM_CR1_CEN);
  *step_low = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6) == GPIO_PIN_RESET;
}

bool z_hw_idle(void)
{
  bool timer_stopped, step_low;
  z_hw_idle_evidence(&timer_stopped, &step_low);
  return timer_stopped && step_low;
}

bool z_hw_direction(bool negative)
{
  if (!configured || !z_hw_idle()) return false;
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, negative ? GPIO_PIN_SET : GPIO_PIN_RESET);
  return true;
}

static void reset_cycle(void)
{
  TIM3->CNT = 0;
  TIM3->EGR = TIM_EGR_UG; // reset the prescaler as well as the counter
  TIM3->SR = 0;
  HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);
}

bool z_hw_begin(void)
{
  if (!configured || !z_hw_idle()) return false;
  reset_cycle();
  TIM3->CR1 |= TIM_CR1_CEN;
  return true;
}

bool z_hw_update(void)
{
  return configured && (TIM3->SR & TIM_SR_UIF) != 0U;
}

bool z_hw_complete(void)
{
  if (!configured || (TIM3->SR & (TIM_SR_UIF | TIM_SR_CC1IF)) != (TIM_SR_UIF | TIM_SR_CC1IF) ||
      TIM3->CNT != 0U || !z_hw_idle()) return false;
  TIM3->SR = 0;
  return true;
}

ZTimerPhase z_hw_freeze(void)
{
  if (!configured) return Z_UNCERTAIN;
  // Freeze first, then inspect the stable count and flags. A concurrent update
  // belongs to the old pulse; it cannot start another one in OPM.
  TIM3->CR1 &= ~TIM_CR1_CEN;
  (void)TIM3->CR1;
  __DSB();
  uint32_t sr = TIM3->SR, cnt = TIM3->CNT;
  if (sr & TIM_SR_UIF)
    return cnt == 0U && (sr & TIM_SR_CC1IF) ? Z_COMPLETE : Z_UNCERTAIN;
  if (cnt < Z_TIMER_EDGE && !(sr & TIM_SR_CC1IF)) return Z_LOW;
  if (cnt >= Z_TIMER_EDGE && cnt < Z_TIMER_PERIOD && (sr & TIM_SR_CC1IF)) return Z_HIGH;
  return Z_UNCERTAIN;
}

bool z_hw_resume(void)
{
  if (!configured || TIM3->CNT < Z_TIMER_EDGE || TIM3->CNT >= Z_TIMER_PERIOD ||
      (TIM3->SR & TIM_SR_UIF) || (TIM3->CR1 & TIM_CR1_CEN)) return false;
  TIM3->CR1 |= TIM_CR1_CEN;
  return true;
}

bool z_hw_discard(void)
{
  if (!configured || TIM3->CNT >= Z_TIMER_EDGE ||
      (TIM3->SR & (TIM_SR_UIF | TIM_SR_CC1IF)) || !z_hw_idle()) return false;
  reset_cycle();
  return z_hw_idle();
}

void z_hw_force_low(void)
{
  if (clock_on)
  {
    TIM3->DIER = 0;
    TIM3->CR1 &= ~TIM_CR1_CEN;
    TIM3->CCER = 0;
    TIM3->SR = 0;
    HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);
  }
  z_hw_hold_step_low();
  configured = false;
}
