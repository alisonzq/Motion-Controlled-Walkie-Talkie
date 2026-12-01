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
#include <stdio.h>
#include <string.h>
#include "wifi.h"        /* SPI_WIFI_ISR() for the PE1 interrupt */
#include "wifi_link.h"   /* audio link between the boards: wifi_link_init, _send_frame, _poll, ... */
#include "orientation.h"
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// WIFI_TEST 1: Wi-Fi test. The blue button switches RX/TX, a dummy sound is sent in TX and stats print every second.
// WIFI_TEST 0: the real walkie-talkie. The blue button switches RX/TX, sound comes from the mic (mic_frame) and goes to the speaker (audio_play_frame).
#define WIFI_TEST 0
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
DAC_HandleTypeDef hdac1;
DMA_HandleTypeDef hdma_dac1_ch1;

DFSDM_Filter_HandleTypeDef hdfsdm1_filter0;
DFSDM_Channel_HandleTypeDef hdfsdm1_channel2;
DMA_HandleTypeDef hdma_dfsdm1_flt0;

I2C_HandleTypeDef hi2c2;

SPI_HandleTypeDef hspi3;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
// state machine to show whether the walkie-talkie is receiving or transmitting
static volatile enum {
	//receiving
	RECEIVING,
	//transmitting
	TRANSMITTING
} state ;

int32_t microphone_buffer[320] ;

// audio frames for the Wi-Fi link: 160 int16 samples = 20 ms at 8 kHz
int16_t mic_frame[WIFI_LINK_FRAME_SAMPLES]; // mic code fills this
volatile uint8_t mic_frame_ready = 0; //hand audio from mic code to wifi code
static int16_t rx_frame[WIFI_LINK_FRAME_SAMPLES]; // last frame received from other board


#define PLAYBACK_HALF_SAMPLES 160U
#define PLAYBACK_DMA_SAMPLES  (2U * PLAYBACK_HALF_SAMPLES)

_Alignas(4) static uint16_t playback_dma[PLAYBACK_DMA_SAMPLES];

#define PLAYBACK_QUEUE_FRAMES 4U
#define DAC_MIDPOINT 2048U
/* Playback volume: 0 = muted, 100 = full original amplitude. */
static volatile uint32_t playback_volume_percent = 100U;

static int16_t playback_queue[PLAYBACK_QUEUE_FRAMES][PLAYBACK_HALF_SAMPLES];
static volatile uint32_t playback_write;
static volatile uint32_t playback_read;

/* 1200 samples at 8 kHz = 150 ms. */
#define ECHO_DELAY_SAMPLES 1200U

/* Change polarity every 40 samples: 100 Hz modulation at 8 kHz. */
#define ROBOT_HALF_PERIOD_SAMPLES 40U

static volatile AudioEffect selected_effect = AUDIO_EFFECT_NORMAL;
static AudioEffect active_effect = AUDIO_EFFECT_NORMAL;

static uint32_t distance_mm;
static uint8_t distance_valid;
static float pitch_deg;

static int16_t echo_delay[ECHO_DELAY_SAMPLES];
static uint32_t echo_position = 0;
static uint32_t robot_position = 0;

static IMUData_t imu_raw;
static IMUData_t imu_cal;

static IMUCalibration_t calibration = {0};
static OrientationEKF_t ekf;
static EulerAngles_t angles;

static uint32_t imu_last_update;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C2_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_SPI3_Init(void);
static void MX_DFSDM1_Init(void);
static void MX_DAC1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void log_uart(const char *s)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)s, strlen(s), 100);
}

void audio_set_volume(int32_t percent)
{
    /* Clamp the requested volume to the allowed range. */
    if (percent < 0)
    {
        percent = 0;
    }
    else if (percent > 100)
    {
        percent = 100;
    }

    playback_volume_percent = (uint32_t)percent;
}

uint32_t audio_get_volume(void)
{
    return playback_volume_percent;
}

void audio_set_effect(AudioEffect effect)
{
    if (effect == AUDIO_EFFECT_NORMAL ||
        effect == AUDIO_EFFECT_ROBOT ||
        effect == AUDIO_EFFECT_ECHO)
    {
        selected_effect = effect;
    }
}

AudioEffect audio_get_effect(void)
{
    return selected_effect;
}

void audio_cycle_effect(void)
{
    switch (audio_get_effect())
    {
        case AUDIO_EFFECT_NORMAL:
            audio_set_effect(AUDIO_EFFECT_ROBOT);
            break;

        case AUDIO_EFFECT_ROBOT:
            audio_set_effect(AUDIO_EFFECT_ECHO);
            break;

        default:
            audio_set_effect(AUDIO_EFFECT_NORMAL);
            break;
    }
}

void audio_play_frame(const int16_t *frame)
{
    uint32_t write = playback_write;
    uint32_t next = (write + 1U) % PLAYBACK_QUEUE_FRAMES;

    if (next == playback_read)
    {
        return;  /* Queue is full. Drop the new frame. */
    }

    for (uint32_t i = 0; i < PLAYBACK_HALF_SAMPLES; i++)
    {
        playback_queue[write][i] = frame[i];
    }

    __DMB();
    playback_write = next;
}

void audio_update_tilt_volume(float pitch_deg)
{
    static uint8_t armed = 0;
    static uint8_t neutral_tracking = 0;
    static uint32_t neutral_since = 0;
    static int32_t pending_change = 0;

    uint32_t now = HAL_GetTick();

    /* Neutral position: within 8 degrees of level. */
    if (pitch_deg >= -8.0f && pitch_deg <= 8.0f)
    {
        if (!neutral_tracking)
        {
            neutral_tracking = 1;
            neutral_since = now;
        }

        /* Require 150 ms in neutral before completing a gesture. */
        if ((uint32_t)(now - neutral_since) >= 150U)
        {
            if (pending_change != 0)
            {
                audio_set_volume(
                    (int32_t)audio_get_volume() + pending_change
                );

                pending_change = 0;
            }

            armed = 1;
        }
    }
    else
    {
        neutral_tracking = 0;

        /* Record one gesture, then wait for a return to neutral. */
        if (armed && pitch_deg >= 25.0f)
        {
            pending_change = 10;
            armed = 0;
        }
        else if (armed && pitch_deg <= -25.0f)
        {
            pending_change = -10;
            armed = 0;
        }
    }
}

void audio_update_air_tap(uint32_t distance_mm, uint8_t valid)
{
    /* 0: wait for clear space
       1: ready for a hand
       2: wait for the hand to leave */
    static uint8_t tap_state = 0;

    static uint32_t entered_at = 0;
    static uint32_t last_update = 0;

    uint32_t now = HAL_GetTick();

    /* Cancel a gesture after an invalid reading or a long gap. */
    if (!valid || (uint32_t)(now - last_update) > 500U)
    {
        tap_state = 0;
    }

    last_update = now;

    if (!valid)
    {
        return;
    }

    if (tap_state == 0)
    {
        /* Require clear space before accepting a new gesture. */
        if (distance_mm >= 180U)
        {
            tap_state = 1;
        }
    }
    else if (tap_state == 1)
    {
        /* Hand enters within 10 cm. */
        if (distance_mm <= 100U)
        {
            entered_at = now;
            tap_state = 2;
        }
    }
    else
    {
        uint32_t elapsed = now - entered_at;

        if (elapsed > 600U)
        {
            /* Holding a hand nearby does not count as a quick tap. */
            tap_state = 0;
        }
        else if (distance_mm >= 180U)
        {
            /* Hand leaves within the accepted gesture duration. */
            if (elapsed >= 40U)
            {
                audio_cycle_effect();
            }

            tap_state = 0;
        }
    }
}
static void FillPlaybackHalf(uint16_t *destination)
{
    uint32_t read = playback_read;
    uint8_t have_frame = (read != playback_write);

    /* Keep the same settings throughout this audio block. */
    int32_t volume = (int32_t)playback_volume_percent;
    AudioEffect effect = selected_effect;

    /* Reset effect history when changing modes. */
    if (effect != active_effect)
    {
        memset(echo_delay, 0, sizeof echo_delay);
        echo_position = 0;
        robot_position = 0;
        active_effect = effect;
    }

    __DMB();

    for (uint32_t i = 0; i < PLAYBACK_HALF_SAMPLES; i++)
    {
        /* Missing frame: feed silence through the effect. */
        int32_t input = have_frame ? playback_queue[read][i] : 0;
        int32_t output = input;

        if (effect == AUDIO_EFFECT_ROBOT)
        {
            /* Multiply the voice by a 100 Hz square wave. */
            if (robot_position >= ROBOT_HALF_PERIOD_SAMPLES)
            {
                output = -input;
            }

            robot_position++;

            if (robot_position >= 2U * ROBOT_HALF_PERIOD_SAMPLES)
            {
                robot_position = 0;
            }
        }
        else if (effect == AUDIO_EFFECT_ECHO)
        {
            int32_t delayed = echo_delay[echo_position];

            /* Store the original input for the next delay cycle. */
            echo_delay[echo_position] = (int16_t)input;

            echo_position++;

            if (echo_position >= ECHO_DELAY_SAMPLES)
            {
                echo_position = 0;
            }

            /* Mix current voice and a quieter delayed copy.
               Divide by 7 to keep the result within range. */
            output = (5 * input + 2 * delayed) / 7;
        }

        /* Keep the result within signed 16-bit limits. */
        if (output > 32767)
        {
            output = 32767;
        }
        else if (output < -32768)
        {
            output = -32768;
        }

        /* Apply your existing playback volume. */
        int32_t scaled = (output * volume) / 100;

        /* Convert signed audio to unsigned 12-bit DAC data. */
        destination[i] = (uint16_t)((scaled + 32768) / 16);
    }

    /* Only consume a queue entry if one was available. */
    if (have_frame)
    {
        __DMB();
        playback_read = (read + 1U) % PLAYBACK_QUEUE_FRAMES;
    }
}

void HAL_DAC_ConvHalfCpltCallbackCh1(DAC_HandleTypeDef *hdac)
{
    if (hdac->Instance == DAC1)
    {
        FillPlaybackHalf(&playback_dma[0]);
    }
}

void HAL_DAC_ConvCpltCallbackCh1(DAC_HandleTypeDef *hdac)
{
    if (hdac->Instance == DAC1)
    {
        FillPlaybackHalf(&playback_dma[PLAYBACK_HALF_SAMPLES]);
    }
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
  MX_DMA_Init();
  MX_I2C2_Init();
  MX_USART1_UART_Init();
  MX_SPI3_Init();
  MX_DFSDM1_Init();
  MX_DAC1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */

  FillPlaybackHalf(&playback_dma[0]);
  FillPlaybackHalf(&playback_dma[PLAYBACK_HALF_SAMPLES]);

  if (HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_1,
                        (uint32_t *)playback_dma, PLAYBACK_DMA_SAMPLES,
                        DAC_ALIGN_12B_R) != HAL_OK)
  {
      Error_Handler();
  }

  if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
  {
      Error_Handler();
  }

  char msg[128];
  uint8_t ip[4];

  log_uart("Wi-Fi init...\r\n");
  WifiLinkStatus wl = wifi_link_init(); // starts in RX mode
  if (wl != WIFI_LINK_OK) {
    snprintf(msg, sizeof msg, "Wi-Fi FAILED (step %d), module replied: %.50s\r\n", (int)wl, wifi_link_last_error());
    log_uart(msg);
    Error_Handler();
  }
  wifi_link_get_ip(ip);
  snprintf(msg, sizeof msg, "Wi-Fi ready, IP %d.%d.%d.%d\r\n", ip[0], ip[1], ip[2], ip[3]);
  log_uart(msg);
  wifi_link_get_peer_ip(ip);
  snprintf(msg, sizeof msg, "Other board (PEER_IP): %d.%d.%d.%d\r\n", ip[0], ip[1], ip[2], ip[3]);
  log_uart(msg);

  WifiLinkMode want = WIFI_LINK_MODE_RX; // the mode we should be in
  uint32_t retry_at = HAL_GetTick(); // when to retry a mode switch that failed
  uint32_t switch_fails = 0; // mode switches that failed in a row
  uint32_t send_fails = 0;   // frames that failed to send in a row

#if WIFI_TEST
  uint32_t last_frame = HAL_GetTick();
  uint32_t last_report = HAL_GetTick();
  WifiLinkStats st, prev = {0};
  for (int i = 0; i < WIFI_LINK_FRAME_SAMPLES; i++) {
    mic_frame[i] = (int16_t)(i * 100); // dummy sound: a ramp
  }
  log_uart("WIFI_TEST: press the blue button to switch RX/TX (dummy sound in TX)\r\n");
#else
  log_uart("Ready: press the blue button to talk, press again to listen\r\n");
#endif

  	calibration.gyroscope_bias[0] = 210.839996f;
    calibration.gyroscope_bias[1] = -693.48999f;
    calibration.gyroscope_bias[2] = 777.070007f;

    calibration.accelerometer_bias[0] = -5.921f;
    calibration.accelerometer_bias[1] = -18.448f;
    calibration.accelerometer_bias[2] = 15.2799997f;

    calibration.accelerometer_scale[0] = 1.0f;
    calibration.accelerometer_scale[1] = 1.0f;
    calibration.accelerometer_scale[2] = 1.0f;

    calibration.magnetometer_bias[0] = 149.5f;
    calibration.magnetometer_bias[1] = 2.0f;
    calibration.magnetometer_bias[2] = 17.5f;

    calibration.magnetometer_scale[0] = 1.024055f;
    calibration.magnetometer_scale[1] = 1.00449443f;
    calibration.magnetometer_scale[2] = 0.9727965f;

    if (IMU_Init() != 0) {
        Error_Handler();
    }

    // Read initial sensor values
    IMU_Read(&imu_raw);

    IMU_ApplyGyroCalibration(&imu_raw, &calibration, &imu_cal);

    // Initialize EKF
    if (OrientationEKF_Init(&ekf, &imu_cal) != 0)
    {
        Error_Handler();
    }

    imu_last_update = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // 1. mode selection: follow the blue button (the button interrupt changes state)
    want = (state == TRANSMITTING) ? WIFI_LINK_MODE_TX : WIFI_LINK_MODE_RX;
    if (wifi_link_get_mode() != want && (int32_t)(HAL_GetTick() - retry_at) >= 0) {
      uint32_t t0 = HAL_GetTick();
      wl = wifi_link_set_mode(want);
      if (wl == WIFI_LINK_OK) {
        snprintf(msg, sizeof msg, "---- %s (switch took %lu ms) ----\r\n", want == WIFI_LINK_MODE_TX ? "TX: talking" : "RX: listening", HAL_GetTick() - t0);
        switch_fails = 0;
        send_fails = 0;
      } else {
        snprintf(msg, sizeof msg, "switch to %s failed (step %d): %.40s\r\n", want == WIFI_LINK_MODE_TX ? "TX" : "RX", (int)wl, wifi_link_last_error());
        retry_at = HAL_GetTick() + 1000; // the module refused: try again in 1 s
        switch_fails++;
      }
      log_uart(msg);
    }

    //recovery: the module stopped answering (3 failed switches, or 0.5 s of failed sends).
    // Reset it and rejoin the hotspot, comes back in RX.
    if (switch_fails >= 3 || send_fails >= 25) {
      log_uart("Wi-Fi module stuck: resetting it...\r\n");
      wl = wifi_link_init();
      if (wl == WIFI_LINK_OK) {
        log_uart("Wi-Fi recovered\r\n");
        switch_fails = 0;
        send_fails = 0;
        retry_at = HAL_GetTick();
      } else {
        snprintf(msg, sizeof msg, "Wi-Fi reset failed (step %d): %.40s\r\n", (int)wl, wifi_link_last_error());
        log_uart(msg);
        switch_fails = 3; // keep trying, but not faster than every 2 s
        HAL_Delay(2000);
      }
    }

#if WIFI_TEST
    //pretend to be the mic, one dummy frame every 20 ms
    if (HAL_GetTick() - last_frame >= 20) {
      last_frame = (HAL_GetTick() - last_frame > 100) ? HAL_GetTick() : last_frame + 20; // steady 50/s, no burst after a stall
      mic_frame_ready = 1;
    }
#endif

    // 2. move the audio
    if (wifi_link_get_mode() == WIFI_LINK_MODE_TX) {
      if (mic_frame_ready) {
        mic_frame_ready = 0;
        send_fails = wifi_link_send_frame(mic_frame) ? 0 : send_fails + 1;
      }
    } else if (wifi_link_poll(rx_frame, 5)) { // 1 = a frame arrived
      audio_play_frame(rx_frame);
    }

#if WIFI_TEST
    //stats once per second
    if (HAL_GetTick() - last_report >= 1000) {
      int tx = (wifi_link_get_mode() == WIFI_LINK_MODE_TX);
      wifi_link_get_stats(&st);
      snprintf(msg, sizeof msg, "%s %lu/s  sent %lu (err %lu)  rx %lu  lost %lu  bad %lu  flushed %lu  overheard %lu\r\n",
               tx ? "TX" : "RX",
               tx ? st.sent - prev.sent : st.received - prev.received,
               st.sent, st.send_errors, st.received, st.lost, st.bad, st.flushed, st.overheard);
      log_uart(msg);
      prev = st;
      last_report += 1000;
    }
#endif

    uint32_t imu_now = HAL_GetTick();

	// Update orientation approximately every 10 ms
	if ((uint32_t)(imu_now - imu_last_update) >= 10U) {
		float dt = (float)(imu_now - imu_last_update) / 1000.0f;

		imu_last_update = imu_now;

		IMU_Read(&imu_raw);

		IMU_ApplyCalibration(&imu_raw, &calibration, &imu_cal);

		uint8_t status = OrientationEKF_Update(&ekf, &imu_cal, dt);

		angles = OrientationEKF_GetEuler(&ekf);

		pitch_deg = angles.pitch;

		audio_update_tilt_volume(pitch_deg);
		audio_update_air_tap(distance_mm, distance_valid);
	  }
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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 60;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief DAC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC1_Init(void)
{

  /* USER CODE BEGIN DAC1_Init 0 */

  /* USER CODE END DAC1_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC1_Init 1 */

  /* USER CODE END DAC1_Init 1 */

  /** DAC Initialization
  */
  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_T2_TRGO;
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_ABOVE_80MHZ;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_DISABLE;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC1_Init 2 */

  /* USER CODE END DAC1_Init 2 */

}

/**
  * @brief DFSDM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DFSDM1_Init(void)
{

  /* USER CODE BEGIN DFSDM1_Init 0 */

  /* USER CODE END DFSDM1_Init 0 */

  /* USER CODE BEGIN DFSDM1_Init 1 */

  /* USER CODE END DFSDM1_Init 1 */
  hdfsdm1_filter0.Instance = DFSDM1_Filter0;
  hdfsdm1_filter0.Init.RegularParam.Trigger = DFSDM_FILTER_SW_TRIGGER;
  hdfsdm1_filter0.Init.RegularParam.FastMode = ENABLE;
  hdfsdm1_filter0.Init.RegularParam.DmaMode = ENABLE;
  hdfsdm1_filter0.Init.FilterParam.SincOrder = DFSDM_FILTER_FASTSINC_ORDER;
  hdfsdm1_filter0.Init.FilterParam.Oversampling = 250;
  hdfsdm1_filter0.Init.FilterParam.IntOversampling = 1;
  if (HAL_DFSDM_FilterInit(&hdfsdm1_filter0) != HAL_OK)
  {
    Error_Handler();
  }
  hdfsdm1_channel2.Instance = DFSDM1_Channel2;
  hdfsdm1_channel2.Init.OutputClock.Activation = ENABLE;
  hdfsdm1_channel2.Init.OutputClock.Selection = DFSDM_CHANNEL_OUTPUT_CLOCK_SYSTEM;
  hdfsdm1_channel2.Init.OutputClock.Divider = 60;
  hdfsdm1_channel2.Init.Input.Multiplexer = DFSDM_CHANNEL_EXTERNAL_INPUTS;
  hdfsdm1_channel2.Init.Input.DataPacking = DFSDM_CHANNEL_STANDARD_MODE;
  hdfsdm1_channel2.Init.Input.Pins = DFSDM_CHANNEL_SAME_CHANNEL_PINS;
  hdfsdm1_channel2.Init.SerialInterface.Type = DFSDM_CHANNEL_SPI_RISING;
  hdfsdm1_channel2.Init.SerialInterface.SpiClock = DFSDM_CHANNEL_SPI_CLOCK_INTERNAL;
  hdfsdm1_channel2.Init.Awd.FilterOrder = DFSDM_CHANNEL_FASTSINC_ORDER;
  hdfsdm1_channel2.Init.Awd.Oversampling = 1;
  hdfsdm1_channel2.Init.Offset = 0;
  hdfsdm1_channel2.Init.RightBitShift = 0x00;
  if (HAL_DFSDM_ChannelInit(&hdfsdm1_channel2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DFSDM_FilterConfigRegChannel(&hdfsdm1_filter0, DFSDM_CHANNEL_2, DFSDM_CONTINUOUS_CONV_ON) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DFSDM1_Init 2 */

  /* USER CODE END DFSDM1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x30A175AB;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_4BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 7;
  hspi3.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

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
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 14999;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(WIFI_RST_GPIO_Port, WIFI_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, WIFI_BOOT0_Pin|WIFI_WAKEUP_Pin|led_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(BLE_CS_GPIO_Port, BLE_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(WIFI_CS_GPIO_Port, WIFI_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : btn_Pin */
  GPIO_InitStruct.Pin = btn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(btn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : WIFI_RST_Pin WIFI_CS_Pin */
  GPIO_InitStruct.Pin = WIFI_RST_Pin|WIFI_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : WIFI_BOOT0_Pin WIFI_WAKEUP_Pin led_Pin */
  GPIO_InitStruct.Pin = WIFI_BOOT0_Pin|WIFI_WAKEUP_Pin|led_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : BLE_CS_Pin */
  GPIO_InitStruct.Pin = BLE_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(BLE_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PE1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */

/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* Wi-Fi module: SPI3 interrupt. */
extern SPI_HandleTypeDef hspi;
void SPI3_IRQHandler(void)
{
  HAL_SPI_IRQHandler(&hspi);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == GPIO_PIN_1) /* PE1: Wi-Fi module data ready */
  {
    SPI_WIFI_ISR();
  }
  else if (GPIO_Pin == GPIO_PIN_13) /* PC13: blue push-button */
  {

	  	static uint32_t last_press = 0;
	  	if (HAL_GetTick() - last_press < 200) {
	  		return;
	  	}
	  	last_press = HAL_GetTick();
		HAL_GPIO_TogglePin(led_GPIO_Port, led_Pin);
		switch(state){
		case RECEIVING:
			if (HAL_DFSDM_FilterRegularStart_DMA(&hdfsdm1_filter0,microphone_buffer,320)!= HAL_OK){
				Error_Handler();
			}
			state = TRANSMITTING;
			break;
		case TRANSMITTING:
			if (HAL_DFSDM_FilterRegularStop_DMA(&hdfsdm1_filter0)!= HAL_OK){
				Error_Handler();
			}
			state = RECEIVING;
			break;
		}
  }
}

void HAL_DFSDM_FilterRegConvHalfCpltCallback(DFSDM_Filter_HandleTypeDef *hdfsdm_filter) {
  if (hdfsdm_filter == &hdfsdm1_filter0) {
	  for (int i=0;i<160;i++){
		  mic_frame[i] = (int16_t) (microphone_buffer[i]>> 8);
	  }
	  mic_frame_ready = 1;
  }
}

void HAL_DFSDM_FilterRegConvCpltCallback(DFSDM_Filter_HandleTypeDef *hdfsdm_filter)
{
	  if (hdfsdm_filter == &hdfsdm1_filter0) {
		  for (int i=0;i<160;i++){
			  mic_frame[i] = (int16_t) (microphone_buffer[i+160]>> 8);
		  }
		  mic_frame_ready = 1;
	  }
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

#ifdef  USE_FULL_ASSERT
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
