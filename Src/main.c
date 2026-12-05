/* USER CODE BEGIN Header */
/**
******************************************************************************
* @file           : main.c
* @brief          : Main program body
******************************************************************************
* @attention
*
* Copyright (c) 2025 STMicroelectronics.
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
#include "dma.h"
#include "i2c.h"
#include "i2s.h"
#include "spi.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include "cs43l22.h"
#include "math.h"
#include <stdlib.h> // [ACC] abs() for the accelerometer values

#include "stm32f4_discovery.h"
#include "stm32f4_discovery_accelerometer.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LINE_BUFFER_SIZE 256

// macros to define the sine signal
#define FAST_SIN_FREQ 1000
#define SLOW_SIN_FREQ 500

#define SAMPLING_RATE 48000
#define AUDIO_BUFFER_LENGTH SAMPLING_RATE / SLOW_SIN_FREQ

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
const uint8_t ISR_FLAG_RX    = 0x01;  // Received data
const uint8_t ISR_FLAG_TIM10 = 0x02;  // Timer 10 Period elapsed
const uint8_t ISR_FLAG_TIM11 = 0x04;  // [ACC] Timer 11 period elapsed
const uint8_t ISR_FLAG_BUTTON = 0x08; // [LED] user button pressed or released

// This is the only variable that we will modify both in the ISR and in the main loop
// It has to be declared volatile to prevent the compiler from optimizing it out.
volatile uint8_t isr_flags = 0;

// Commands that we will receive from the PC
const uint8_t COMMAND_CHANGE_FREQ[] = "changefreq"; // Change the frequency
const uint8_t COMMAND_STOP[]        = "stop"; // Go to stop mode
const uint8_t COMMAND_CHANGE_DUTY[] = "changedut"; // [PWM] change the duty cycle
const uint8_t COMMAND_LED_PWM[] = "ledpwm"; // [LED] LED_BLINK follows the PWM
const uint8_t COMMAND_LED_MAN[] = "ledman"; // [LED] LED_BLINK in manual mode
const uint8_t COMMAND_LED_ON[]  = "ledon";  // [LED] turn LED_BLINK ON
const uint8_t COMMAND_LED_OFF[] = "ledoff"; // [LED] turn LED_BLINK OFF
const uint8_t COMMAND_PWM_MAN[] = "pwmman"; // [PWMMAN] set the PWM period with the button
const uint8_t COMMAND_ACC_ON[]  = "accon";  // [ACC] start the accelerometer readings
const uint8_t COMMAND_ACC_OFF[] = "accoff"; // [ACC] stop the readings and LEDs off
const uint8_t COMMAND_MUTE[]   = "mute";   // [AUDIO] mute the sound
const uint8_t COMMAND_UNMUTE[] = "unmute"; // [AUDIO] sound again
const uint8_t COMMAND_STANDBY[] = "standby"; // [LOWPOW] go to standby mode
// Buffer for command
static uint8_t line_ready_buffer[LINE_BUFFER_SIZE]; // Stable buffer for main

// Audio buffer
int16_t buffer_audio[2 * AUDIO_BUFFER_LENGTH];

// [PWM] current settings
//not volatile because they are only used in the main loop
static uint32_t pwm_period_ticks = 10000; // 1 tick = 0.1 ms, so 1 s = 1 Hz
static uint32_t pwm_duty_percent = 50; // percentage of the period with the LED ON
static uint8_t  pwm_is_on        = 0; // 1 = ON part of the period, 0 = OFF part

// [PWM] periods in ticks: slow 1 Hz, medium 2 Hz, fast 4 Hz
static const uint32_t PWM_PERIODS[] = {10000, 5000, 2500};
static uint8_t pwm_freq_index = 0; // position in PWM_PERIODS, start with slow
// [PWM] duty cycles in percent
static const uint32_t PWM_DUTIES[] = {25, 50, 75};
static uint8_t pwm_duty_index = 1; // position in PWM_DUTIES, start with 50%

// [LED] who controls LED_BLINK: the PWM or the user (commands and button)
const uint8_t LED_MODE_PWM = 0;
const uint8_t LED_MODE_MANUAL = 1;
static uint8_t led_mode = 0; // start in PWM mode
static uint8_t led_manual_on = 0; // LED_BLINK state in manual mode

// [LED] button state to ignore the bounces
const uint32_t BUTTON_DEBOUNCE_MS = 30;
static uint8_t  button_pressed        = 0;
static uint32_t button_last_change_ms = 0;

// [PWMMAN] set the PWM period with the time the user button is held
static uint8_t pwmman_waiting = 0; // 1 after the pwmman command until the button is released
static uint8_t pwmman_measuring = 0; // 1 while the button is held and TIM2 counts
// [PWMMAN] limits in ticks (0.1 ms): 0.125 s (8 Hz) to 2 s (0.5 Hz)
const uint32_t PWMMAN_MIN_TICKS = 1250;
const uint32_t PWMMAN_MAX_TICKS = 20000;

// [ACC] accelerometer read every 10 ms with TIM11
static uint8_t acc_ready   = 0; // 1 if the sensor answered at startup
static uint8_t acc_enabled = 0; // 1 between accon and accoff

// [AUDIO] sine frequency, 1000 x the PWM frequency (1 Hz -> 1000 Hz)
//starts at 1000 Hz
static uint32_t sin_freq = FAST_SIN_FREQ;
static uint8_t audio_muted = 0; // 1 after mute, 0 after unmute
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

// Interrupt handlers
void handle_new_line();

// [PWM] handler for the TIM10 flag
void handle_timer10();

// Commands
void go_to_stop();
void change_freq(); // [PWM] go to the next frequency
void change_duty(); // [PWM] go to the next duty cycle
// Helper functions
void init_codec_and_play();
// [LED] button and LED_BLINK modes
void handle_button();
void set_manual_led(uint8_t on);
void send_text(const char *text);
void pwmman_button(uint8_t pressed); // [PWMMAN] measure the press time with TIM2
// [ACC] accelerometer
void acc_start();
void acc_stop();
void handle_timer11();
void set_acc_leds(uint8_t x_on, uint8_t y_on, uint8_t z_on);
// [AUDIO] sound that follows the PWM frequency
void update_audio_frequency();
void go_to_standby(); // [LOWPOW] standby mode
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_I2S3_Init();
  MX_SPI1_Init();
  MX_USB_DEVICE_Init();
  MX_TIM2_Init();
  MX_TIM10_Init();
  MX_TIM11_Init();
  /* USER CODE BEGIN 2 */
  // [AUDIO] start the sound at startup
  init_codec_and_play();
  // [PWM] start TIM10 with its update interrupt
    HAL_TIM_Base_Start_IT(&htim10);

  // [ACC] driver sets up the sensor then we start reading it every 10 ms
  acc_ready = (BSP_ACCELERO_Init() == ACCELERO_OK);
  acc_start();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // We check if that there are NO interrupts pending before going into sleep
    if (isr_flags == 0)
    {
      // Go to sleep, waiting for interrupt (WFI).
      HAL_PWR_EnterSLEEPMode(PWR_MAINREGULATOR_ON,PWR_SLEEPENTRY_WFI);
    }

    // This is needed for the UART transmission
    if (isr_flags & ISR_FLAG_RX)
    {
      isr_flags &= ~ISR_FLAG_RX;
      handle_new_line();
    }
    // [PWM] when TIM10 reaches ARR switch the LED between ON and OFF
    if (isr_flags & ISR_FLAG_TIM10)
    {
      isr_flags &= ~ISR_FLAG_TIM10;
      handle_timer10();
    }
    // [LED] user button pressed or released
    if (isr_flags & ISR_FLAG_BUTTON)
    {
      isr_flags &= ~ISR_FLAG_BUTTON;
      handle_button();
    }
    // [ACC] every 10 ms TIM11 reaches ARR: read the accelerometer and update the 3 LEDs
    if (isr_flags & ISR_FLAG_TIM11)
    {
      isr_flags &= ~ISR_FLAG_TIM11;
      handle_timer11();
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

// All of this is used to manage commands from serial interface
static uint8_t line_buffer[LINE_BUFFER_SIZE];
static uint32_t line_len = 0;
void CDC_ReceiveCallBack(uint8_t *buf, uint32_t len)
{
  // Prevent overflow, does not handle the command
  if (line_len + len >= LINE_BUFFER_SIZE)
  {
    line_len = 0;
    return;
  }

  // Append received chunk
  memcpy(&line_buffer[line_len], buf, len);
  line_len += len;

  // Process all complete lines
  while (1)
  {
    // Look for '\n' or '\r' inside line_buffer
    uint8_t *line_feed = memchr(line_buffer, '\n', line_len);
    if (line_feed == NULL){
      line_feed = memchr(line_buffer, '\r', line_len);
      if (line_feed == NULL)
      break;
    }

    // Replace \n or \r by terminator
    *line_feed = '\0';

    // Remove optional '\r' in case input was \r\n
    if (line_feed > line_buffer && *(line_feed - 1) == '\r')
    *(line_feed - 1) = '\0';

    uint32_t processed = (line_feed + 1) - line_buffer;

    // Signal the main that there is a new line ready to be checked
    memcpy(line_ready_buffer, line_buffer, processed);
    isr_flags |= ISR_FLAG_RX;

    // Move leftover bytes to start
    line_len -= processed;
    memmove(line_buffer, line_buffer + processed, line_len);
  }
}

/**
* @brief  Handle possible new command
* @retval None
*/
void handle_new_line()
{
  if (memcmp(line_ready_buffer, COMMAND_CHANGE_FREQ, sizeof(COMMAND_CHANGE_FREQ)) == 0)
  {
    change_freq(); //[PWM] previously commented out
  }
  // [PWM] go to the next duty cycle
  else if (memcmp(line_ready_buffer, COMMAND_CHANGE_DUTY, sizeof(COMMAND_CHANGE_DUTY)) == 0)
  {
    change_duty();
  }
    // [LED] LED_BLINK follows the PWM again
  else if (memcmp(line_ready_buffer, COMMAND_LED_PWM, sizeof(COMMAND_LED_PWM)) == 0)
  {
    led_mode = LED_MODE_PWM;
  }
  // [LED] LED_BLINK controlled by commands and button(it starts OFF)
  else if (memcmp(line_ready_buffer, COMMAND_LED_MAN, sizeof(COMMAND_LED_MAN)) == 0)
  {
    led_mode = LED_MODE_MANUAL;
    set_manual_led(0);
  }
  // [LED] turn LED_BLINK ON (only in manual mode)
  else if (memcmp(line_ready_buffer, COMMAND_LED_ON, sizeof(COMMAND_LED_ON)) == 0)
  {
    if (led_mode == LED_MODE_MANUAL) {
      set_manual_led(1);
    }
    else {
      send_text("ledon needs manual mode, send ledman first\r\n");
    }
  }
  // [LED] turn LED_BLINK OFF (only in manual mode)
  else if (memcmp(line_ready_buffer, COMMAND_LED_OFF, sizeof(COMMAND_LED_OFF)) == 0)
  {
    if (led_mode == LED_MODE_MANUAL) {
      set_manual_led(0);
    }
    else {
      send_text("ledoff needs manual mode, send ledman first\r\n");
    }
  }
  // [PWMMAN] the next button press sets the PWM period
  else if (memcmp(line_ready_buffer, COMMAND_PWM_MAN, sizeof(COMMAND_PWM_MAN)) == 0)
  {
    pwmman_waiting = 1;
    send_text("hold the user button, the press time becomes the PWM period\r\n");
  }
  // [ACC] start the readings every 10 ms
  else if (memcmp(line_ready_buffer, COMMAND_ACC_ON, sizeof(COMMAND_ACC_ON)) == 0)
  {
    if (acc_ready) {
      acc_start();
    }
    else {
      send_text("accelerometer not found\r\n");
    }
  }
  // [ACC] stop the readings and turn the 3 LEDs off
  else if (memcmp(line_ready_buffer, COMMAND_ACC_OFF, sizeof(COMMAND_ACC_OFF)) == 0)
  {
    acc_stop();
  }
  // [LOWPOW] standby mode, the reset button wakes the board
  else if (memcmp(line_ready_buffer, COMMAND_STANDBY, sizeof(COMMAND_STANDBY)) == 0)
  {
    go_to_standby();
  }
  else if (memcmp(line_ready_buffer, COMMAND_STOP, sizeof(COMMAND_STOP)) == 0)
  {
    go_to_stop();
  }
  // [AUDIO] silence the codec, the DMA keeps running
  else if (memcmp(line_ready_buffer, COMMAND_MUTE, sizeof(COMMAND_MUTE)) == 0)
  {
    audio_muted = 1;
    cs43l22_mute();
  }
  // [AUDIO] sound again
  else if (memcmp(line_ready_buffer, COMMAND_UNMUTE, sizeof(COMMAND_UNMUTE)) == 0)
  {
    audio_muted = 0;
    cs43l22_unmute();
  }

  else
  {
    // If we receive an unknown command, we send an error message back to the PC
    CDC_Transmit_FS((uint8_t*)"Unknown command\r\n", 17);
  }
}

void init_codec_and_play()
{
  cs43l22_init();
  // sine signal
  // [AUDIO] using sin_freq (1000 x PWM frequency) instead of SLOW_SIN_FREQ
  for(int i = 0; i < SAMPLING_RATE / sin_freq;i++)
  {
    buffer_audio[2 * i] = 10000 * sin(2 * 3.14 * sin_freq * i / SAMPLING_RATE);
    buffer_audio[2 * i + 1] = 10000 * sin(2 * 3.14 * sin_freq * i / SAMPLING_RATE);
  }
  cs43l22_play(buffer_audio, 2 * (SAMPLING_RATE / sin_freq));
  // [LOWPOW] the buffer never changes while playing 
  //the half and end of buffer DMA interrupts are not needed and would only wake the CPU from sleep
  __HAL_DMA_DISABLE_IT(hi2s3.hdmatx, DMA_IT_HT | DMA_IT_TC);
}

/**
* @brief [AUDIO] restart the sound at 1000 x the PWM frequency
*/
void update_audio_frequency()
{
  // PWM frequency = 10000 / pwm_period_ticks, so 1000 x PWM = 10000000 / pwm_period_ticks
  sin_freq = 10000000 / pwm_period_ticks;
  // stop the codec, then init and play again
  cs43l22_stop();
  init_codec_and_play();
  // restarting the codec turns the sound back on
  //keep it silent if mute was sent
  if (audio_muted) {
    cs43l22_mute();
  }
}

/**
* @brief Go to stop mode
* @retval None
*/
void go_to_stop()
{
  // [LOWPOW] reply before the USB clock stops
  send_text("stop mode, press the user button to wake up\r\n");
  HAL_Delay(10);

  // [LOWPOW] stop TIM10 and TIM11 and clear their pending flags
  //otherwise a timer interrupt still pending would end the stop mode
  HAL_TIM_Base_Stop_IT(&htim10);
  HAL_TIM_Base_Stop_IT(&htim11);
  isr_flags &= ~(ISR_FLAG_TIM10 | ISR_FLAG_TIM11);

  // [LOWPOW] all user LEDs off
  HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, GPIO_PIN_RESET);
  set_acc_leds(0, 0, 0);

  // To avoid noise during stop mode
  cs43l22_stop();

  // Required otherwise the audio wont work after wakeup
  HAL_I2S_DeInit(&hi2s3);

  // We disable the systick interrupt before going to stop (1ms tick)
  // Otherwise we would be woken up every 1ms
  HAL_SuspendTick();

  HAL_PWR_EnterSTOPMode(PWR_MAINREGULATOR_ON, PWR_SLEEPENTRY_WFI);

  // We need to reconfigure the system clock after waking up.
  // After exiting from stop mode, the system clock is reset to the default
  // which is not the same we configure in cubeMx, so we do it as done
  // during the init, by calling SystemClock_Config().
  SystemClock_Config();
  HAL_ResumeTick();

  // [LOWPOW] the wake-up press is not a normal button press
  button_pressed = 1;
  button_last_change_ms = HAL_GetTick();
  isr_flags &= ~ISR_FLAG_BUTTON;

  // Required otherwise the audio wont work after wakeup
  MX_I2S3_Init();

  init_codec_and_play();
  // [LOWPOW] keep the mute state
  if (audio_muted) {
    cs43l22_mute();
  }

  // [LOWPOW] restore timers and LED_BLINK as before stop
  HAL_TIM_Base_Start_IT(&htim10);
  if (acc_enabled) {
    HAL_TIM_Base_Start_IT(&htim11);
  }
  if (led_mode == LED_MODE_MANUAL) {
    set_manual_led(led_manual_on);
  }
  // [LOWPOW] pwm mode: LED back to the phase TIM10 was in
  else {
    HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, pwm_is_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }

  send_text("woke up from stop mode\r\n");
}

/**
* @brief [LOWPOW] go to standby mode, only the reset button wakes the board
*/
void go_to_standby()
{
  // [LOWPOW] reply before the USB clock stops
  send_text("standby mode, press the reset button to wake up\r\n");
  HAL_Delay(10);

  // [LOWPOW] codec off, it is not powered down by standby
  cs43l22_stop();

  // [LOWPOW] wake-up is a reset
  HAL_PWR_EnterSTANDBYMode();
}
/**
* @brief [PWM] [ACC] called by the HAL when a timer reaches ARR (interrupt context)
*        it only sets the flag of that timer
*/
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
  if (htim -> Instance == TIM10){
    isr_flags |= ISR_FLAG_TIM10;
  }
  // [ACC] 10 ms elapsed, time to read the accelerometer
  else if (htim -> Instance == TIM11){
    isr_flags |= ISR_FLAG_TIM11;
  }
}
/**
* @brief [PWM] switch the LED between ON and OFF, and load how long the new state lasts
*/
void handle_timer10(){
  uint32_t on_ticks = pwm_period_ticks * pwm_duty_percent / 100;
  uint32_t off_ticks = pwm_period_ticks - on_ticks;
  pwm_is_on = !pwm_is_on;

  //the timer counts from 0 to ARR included
  //N ticks need ARR=N-1
  __HAL_TIM_SET_AUTORELOAD(&htim10, (pwm_is_on ? on_ticks : off_ticks) -1);
    // [PWM] restart the count from 0: if the main loop was late, the counter
  // could already be past the new ARR and would run to 65535 (about 6.5 s)
  __HAL_TIM_SET_COUNTER(&htim10, 0);
    // [LED] in manual mode the timer keeps running but does not touch the LED
  if (led_mode == LED_MODE_PWM) {
    HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, pwm_is_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
}

/**
* @brief [PWM] go to the next frequency: slow -> medium -> fast -> slow...
*/
void change_freq()
{
  if (pwm_freq_index == 0) { // slow -> medium
    pwm_freq_index = 1;
  }
  else if (pwm_freq_index == 1) { // medium -> fast
    pwm_freq_index = 2;
  }
  else { // fast -> slow
    pwm_freq_index = 0;
  }
  // handle_timer10 uses the new period to compute the next ARR
  pwm_period_ticks = PWM_PERIODS[pwm_freq_index];
  update_audio_frequency(); // [AUDIO] the sound follows the new PWM frequency
}
/**
* @brief [PWM] go to the next duty cycle: 50% -> 75% -> 25% -> 50%...
*/
void change_duty()
{
  if (pwm_duty_index == 0) { //25% -> 50%
    pwm_duty_index = 1;
  }
  else if (pwm_duty_index == 1) { //50% -> 75%
    pwm_duty_index = 2;
  }
  else { //75% -> 25%
    pwm_duty_index = 0;
  }
  // handle_timer10 uses the new duty cycle to compute the next ARR
  pwm_duty_percent = PWM_DUTIES[pwm_duty_index];
}
/**
* @brief [LED] called by the HAL on each edge of an EXTI pin
*        it only sets a flag
*/
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == USER_BUTTON_Pin) {
    isr_flags |= ISR_FLAG_BUTTON;
  }
}
/**
* @brief [LED] button pressed or released: filter the bounces, then act on a press
*/
void handle_button()
{
  // the button pulls PA0 high while it is pressed
  uint8_t pressed = (HAL_GPIO_ReadPin(USER_BUTTON_GPIO_Port, USER_BUTTON_Pin) == GPIO_PIN_SET);

  // same level as before pressing: the edge was a bounce
  if (pressed == button_pressed) {
    return;
  }
  // still bouncing
  if (HAL_GetTick() - button_last_change_ms < BUTTON_DEBOUNCE_MS) {
    return;
  }
  button_pressed = pressed;
  button_last_change_ms = HAL_GetTick();

    // [PWMMAN] after the pwmman command the button measures the time instead
  if (pwmman_waiting) {
    pwmman_button(pressed);
    return;
  }

  // in manual mode each press toggles LED_BLINK
  if (pressed && led_mode == LED_MODE_MANUAL) {
    set_manual_led(!led_manual_on);
  }
}
/**
* @brief [LED] turn LED_BLINK ON (1) or OFF (0) in manual mode
*/
void set_manual_led(uint8_t on)
{
  led_manual_on = on;
  HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
* @brief [LED] send a text reply to the PC over USB
*/
void send_text(const char *text)
{
  CDC_Transmit_FS((uint8_t*)text, strlen(text));
}
/**
* @brief [PWMMAN] start TIM2 when the button is pressed, read it when released
*/
void pwmman_button(uint8_t pressed)
{
  if (pressed) {
    // count from 0, 1 tick = 0.1 ms like TIM10
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    HAL_TIM_Base_Start(&htim2);
    pwmman_measuring = 1;
  }
  else if (pwmman_measuring) {
    uint32_t ticks = __HAL_TIM_GET_COUNTER(&htim2);
    HAL_TIM_Base_Stop(&htim2);
    pwmman_measuring = 0;
    pwmman_waiting = 0;

    // keep the period inside the limits of TIM10 and of the audio buffer
    if (ticks < PWMMAN_MIN_TICKS) {
      ticks = PWMMAN_MIN_TICKS;
    }
    if (ticks > PWMMAN_MAX_TICKS) {
      ticks = PWMMAN_MAX_TICKS;
    }

    // the press time becomes the PWM period, used from the next TIM10 interrupt
    pwm_period_ticks = ticks;
    send_text("new PWM period set\r\n");
    update_audio_frequency(); // [AUDIO] the sound follows the new PWM frequency
  }
}
/**
* @brief [ACC] start TIM11: from now on the accelerometer is read every 10 ms
*/
void acc_start()
{
  // the sensor did not answer at startup: nothing to read
  if (!acc_ready) {
    return;
  }
  acc_enabled = 1;
  HAL_TIM_Base_Start_IT(&htim11);
}

/**
* @brief [ACC] stop TIM11 and turn the 3 accelerometer LEDs off
*/
void acc_stop()
{
  acc_enabled = 0;
  HAL_TIM_Base_Stop_IT(&htim11);
  //drop a reading that may already be waiting in the flags
  isr_flags &= ~ISR_FLAG_TIM11;
  set_acc_leds(0, 0, 0);
}

/**
* @brief [ACC] read X, Y, Z and light only the LED of the axis with the largest absolute value
*/
void handle_timer11()
{
  int16_t xyz[3];
  BSP_ACCELERO_GetXYZ(xyz);

  // absolute values, abs() works on 32-bit int so -32768 becomes 32768 without overflow
  int32_t abs_x = abs(xyz[0]);
  int32_t abs_y = abs(xyz[1]);
  int32_t abs_z = abs(xyz[2]);

  if (abs_x == 0 && abs_y == 0 && abs_z == 0) {
    set_acc_leds(0, 0, 0); // all zero: all LEDs off
  }
  else if (abs_x >= abs_y && abs_x >= abs_z) {
    set_acc_leds(1, 0, 0); // X is the largest
  }
  else if (abs_y >= abs_z) {
    set_acc_leds(0, 1, 0); // Y is the largest
  }
  else {
    set_acc_leds(0, 0, 1); // Z is the largest
  }
}

/**
* @brief [ACC] set the 3 accelerometer LEDs: X green, Y orange, Z red
*/
void set_acc_leds(uint8_t x_on, uint8_t y_on, uint8_t z_on)
{
  HAL_GPIO_WritePin(LED_ACC_X_GPIO_Port, LED_ACC_X_Pin, x_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_ACC_Y_GPIO_Port, LED_ACC_Y_Pin, y_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_ACC_Z_GPIO_Port, LED_ACC_Z_Pin, z_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
/* USER CODE END 4 */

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
