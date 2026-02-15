#include "stm32l5xx.h"

/* =========================
   Board pin definitions
	 Ilkan, this was mostly ChatGPT generated originally, but now I've gone through it now and modified it a bunch
	 and added some macros so I can understand what the heck is going on, but now there's a simple state
	 machine with 3 settings.
	 
	 the circuit is basically the same as what you had from Claude
	 I'm not an EE, so I'm learning bare with me, but here's the wiring:
	 
	 Motor Circuit:
	 12V Bench Power -> Motor + Terminal
	 Motor - Terminal -> Mosfet Drain
	 Diode Across the terminals
	 
	 Pwm to toggle the mosfet lives on PA3
	 GPIOA3 -> 100 Ohm Resistor -> Mosfet Gate
	 Mosfet Gate -> 100k Ohm Resistor -> Ground

	 Mosfet Source connected to ground.

	 The 100 Ohm Resistor is because (I didn't know this, learned from the internet) apparently the MOSFET will behave like a Capacitor,
	 and like a short briefly during switching; this resistor will prevent high current from being pulled from the MCU during the
	 switching on the mosfet.

	 The 100k Ohm resistor is pull DOWN so that default behavior is OFF.
	 
   ========================= */

/* =========================
   Macros

   Various Macros to keep things easier to read.  I'm intentionally introducing such horrifying
   potential spaghettifying code because it let's me write C like Python and plus I need the
   practice, and it's cool.  I should stash this in another file, but for now this is fine.
   ========================= */


// LED macros of various sorts...
#define GREEN_LED_PORT      GPIOC
#define GREEN_LED_PIN       7

#define RED_LED_PORT        GPIOA
#define RED_LED_PIN         9

#define BLUE_LED_PORT       GPIOB
#define BLUE_LED_PIN        7

// pc13 - user button (active-high per setup)
#define USER_BUTTON_PORT    GPIOC
#define USER_BUTTON_PIN     13

/* PWM output: PA3 = TIM2_CH4 (AF1) */
#define PWM_PORT            GPIOA
#define PWM_PIN             3u
#define PWM_AF              1u   /* AF1 */

/* PWM params */
/*
  chatGPT recommended 20kHz, it seems fine
  then I dropped in default DUTY %s, these seemed "nice"
  total trial and error to see how it felt
 */
#define PWM_HZ              20000u
static const uint8_t DUTY_PERCENT[3] = { 10u, 40u, 90u };

/* Debounce */
#define DEBOUNCE_COUNT      25000u  /* adjust if needed honestly, I think this could probably be 0 without a problem */


#define SETUP_LED(COLOR) \
  do { \
    COLOR##_LED_PORT->MODER &= ~(3u << (COLOR##_LED_PIN * 2u)); \
    COLOR##_LED_PORT->MODER |=  (1u << (COLOR##_LED_PIN * 2u)); \
    COLOR##_LED_PORT->OTYPER  &= ~(1u << COLOR##_LED_PIN); \
    COLOR##_LED_PORT->OSPEEDR &= ~(3u << (COLOR##_LED_PIN * 2u)); \
    COLOR##_LED_PORT->PUPDR   &= ~(3u << (COLOR##_LED_PIN * 2u)); \
  } while(0)

#define LED_ON(COLOR) \
  do { COLOR##_LED_PORT->BSRR = (1u << COLOR##_LED_PIN); } while(0)

#define LED_OFF(COLOR) \
  do { COLOR##_LED_PORT->BSRR = (1u << (COLOR##_LED_PIN + 16u)); } while(0)

/* =========================
   some helper functions
   ========================= */

static inline uint32_t USER_BUTTON_PRESSED(void)
{
  return (USER_BUTTON_PORT->IDR & (1u << USER_BUTTON_PIN)) ? 1u : 0u;
}

static inline void debounce_delay(void)
{
  for (volatile uint32_t i = 0; i < DEBOUNCE_COUNT; i++) { __NOP(); }
}

static void tim2_force_update(void)
{
  // this forces timer 2 to update immediately
  // this is good for PWM updates
  TIM2->EGR = TIM_EGR_UG;
}

static void tim2_ch4_set_duty_percent(uint8_t duty)
{
  // pat notes so this makes any sense at all
  // ARR = Auto-Reload Register, that's the TOP of the counter in the MCU
  // when you pop over the top of the counter, you go back to zero
  // expects 0-100, basically setting the percent to PWM
  if (duty > 100u) duty = 100u;


  /*
    CCR = Capture / Compare Register
    Capture for incoming signals - compare for generating outputs (PWM, etc.)
    in the MCU in PWM mode, the output is HIGH when CNT < CCR4
    and LOW otherwise.
   */
  uint32_t period = (uint32_t)TIM2->ARR + 1u;  // getting length of the cycle and adding 1 since you start from 0 not one
  uint32_t ccr = (period * (uint32_t)duty) / 100u; 
  if (ccr > period) ccr = period;  // safety clamp to protect from rounding overflow

  TIM2->CCR4 = ccr;  // this is what the function really wants to do - set the value as a %
  tim2_force_update();  // then we force the update
}

static void tim2_ch4_pwm_init_pa3(uint32_t pwm_hz)
{
  // I should make this into a macro later so it's easy to configure
  // but right now, with bare metal this is kind of easier to reason
  // about.  I'll come back to this later -pat

  // enable clocks for GPIOA and the TIM2 register, then let them initialize.
  RCC->AHB2ENR  |= RCC_AHB2ENR_GPIOAEN;
  RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
  (void)RCC->AHB2ENR;
  (void)RCC->APB1ENR1;

  /* PA3 -> AF1 (TIM2_CH4)
     first set up PA3 with the alternate function, then apparently you have to
     to connect them to the PWM port
   */
  PWM_PORT->MODER &= ~(3u << (PWM_PIN * 2u));
  PWM_PORT->MODER |=  (2u << (PWM_PIN * 2u));

  PWM_PORT->AFR[0] &= ~(0xFu << (PWM_PIN * 4u));
  PWM_PORT->AFR[0] |=  ((uint32_t)PWM_AF << (PWM_PIN * 4u));


  /* now set up the PWM port */
  PWM_PORT->OTYPER  &= ~(1u << PWM_PIN);
  PWM_PORT->OSPEEDR &= ~(3u << (PWM_PIN * 2u));
  PWM_PORT->OSPEEDR |=  (1u << (PWM_PIN * 2u));
  PWM_PORT->PUPDR   &= ~(3u << (PWM_PIN * 2u));

  /* Timer tick: 1 MHz */
  SystemCoreClockUpdate();
  uint32_t sys = SystemCoreClock;

  uint32_t psc = (sys / 1000000u);
  if (psc == 0u) psc = 1u;
  psc -= 1u;

  uint32_t arr = (1000000u / pwm_hz);  // this is calculating what we'll use as ARR
  if (arr == 0u) arr = 1u;
  arr -= 1u;

  TIM2->CR1 = 0;
  TIM2->PSC = (uint16_t)psc;
  TIM2->ARR = (uint32_t)arr;

  /* CH4 PWM mode 1 + preload */
  TIM2->CCMR2 &= ~TIM_CCMR2_OC4M;
  TIM2->CCMR2 |=  (6u << TIM_CCMR2_OC4M_Pos);
  TIM2->CCMR2 |=  TIM_CCMR2_OC4PE;

  TIM2->CCR4 = 0u;
  TIM2->CCER |= TIM_CCER_CC4E;
  TIM2->CR1  |= TIM_CR1_ARPE;

  tim2_force_update();
  TIM2->CR1 |= TIM_CR1_CEN;
}

/* =========================
   LEDs for speed mode
   ========================= */

static void leds_show_speed(uint32_t idx)
{
  /* Always show the currently selected speed (latched) */
  LED_OFF(RED);
  LED_OFF(BLUE);
  LED_OFF(GREEN);

  if (idx == 0u)      LED_ON(RED);    /* slow */
  else if (idx == 1u) LED_ON(BLUE);   /* med */
  else                LED_ON(GREEN);  /* fast */
}

/* =========================
   Setup
   ========================= */

static void configure_tools(void)
{
  RCC->AHB2ENR |= RCC_AHB2ENR_GPIOCEN | RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN;
  (void)RCC->AHB2ENR;

  SETUP_LED(GREEN);
  SETUP_LED(RED);
  SETUP_LED(BLUE);

  /* button input, no internal pull */
  USER_BUTTON_PORT->MODER &= ~(3u << (USER_BUTTON_PIN * 2u));
  USER_BUTTON_PORT->PUPDR &= ~(3u << (USER_BUTTON_PIN * 2u));

  tim2_ch4_pwm_init_pa3(PWM_HZ);
  tim2_ch4_set_duty_percent(0u);
}

/* =========================
   Main
   ========================= */

int main(void)
{
  configure_tools();

  uint32_t speed_idx = 0u;
  leds_show_speed(speed_idx); /* stay illuminated between uses */

  uint32_t last_btn = USER_BUTTON_PRESSED();

  while (1)
  {
    uint32_t btn = USER_BUTTON_PRESSED();

    if (btn)
    {
      /* While held: run at current selected speed */
      tim2_ch4_set_duty_percent(DUTY_PERCENT[speed_idx]);
    }
    else
    {
      /* Not held: motor off, but KEEP LED showing selected speed */
      tim2_ch4_set_duty_percent(0u);
    }

    /* On release: advance speed */
    if (last_btn && !btn)
    {
      debounce_delay();
      if (!USER_BUTTON_PRESSED())
      {
        speed_idx++;
        if (speed_idx >= 3u) speed_idx = 0u;
        leds_show_speed(speed_idx); /* update immediately and keep it */
      }
    }

    last_btn = btn;
  }
}
