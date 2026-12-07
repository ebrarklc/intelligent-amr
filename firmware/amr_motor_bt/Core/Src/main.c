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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "usbd_cdc_if.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* --- PWM ve komut --- */
#define PWM_MAX        8399
#define DUTY_LIMIT     1.00f
#define CMD_TIMEOUT_MS 1000     /* Bluetooth: bu surede komut gelmezse dur */
#define USB_TIMEOUT_MS 500      /* ROS 2 (USB): bu surede $V gelmezse dur */
#define ODOM_PERIOD_MS 20       /* USB odometri yayini: 50 Hz */

/* --- Yon duzeltmeleri (olculdu) --- */
#define MOTOR_L_SIGN   (-1)
#define MOTOR_R_SIGN   (-1)
#define LEFT_SIGN      (+1)
#define RIGHT_SIGN     (-1)

/* --- Geometri (kalibre edildi) --- */
#define CPR            275.3f   /* tekerlek turu basina sayim */
#define WHEEL_D        0.1276f  /* tekerlek capi [m]: 1 m itme testi */
#define TRACK          0.325f   /* ETKIN aks [m]: 180 derece donus testi */
#define M_PER_COUNT    (3.14159265f * WHEEL_D / CPR)
#define VEL_N          5        /* hiz penceresi: 5 x 10 ms */

/* --- Hiz kontrolu: PI + feedforward + senkron --- */
#define CTRL_DT        0.01f    /* 100 Hz */
#define ACC_MAX        1.0f     /* m/s^2 */
#define KFF            0.103f   /* PWM / (m/s) */
#define V_STATIC       0.05f    /* m/s */
#define U0_STATIC      0.70f    /* dururken: yerden kalkis */
#define U0_KIN         0.30f    /* yerde hareket halinde */
#define KP             1.00f
#define KI             3.00f
#define I_LIMIT        0.20f
#define KSYNC          0.50f    /* iki tekerlegi esitleyen senkron kazanci */

/* --- Hizli mod (dogrudan PWM) --- */
#define FAST_RAMP      0.03f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
/* --- Bluetooth (telefon) komut --- */
static uint8_t           rx_byte;
static volatile char     last_cmd    = 'S';
static volatile uint32_t last_cmd_ms = 0;
static volatile float    speed       = 0.30f;   /* m/s */
static volatile float    target_l = 0.0f, target_r = 0.0f;
static volatile uint8_t  fast_mode = 0;         /* 0: PID, 1: hizli mod */

/* --- USB (ROS 2) komut --- */
extern USBD_HandleTypeDef hUsbDeviceFS;
static volatile int32_t  usb_v_mm   = 0;        /* mm/s */
static volatile int32_t  usb_w_mrad = 0;        /* mrad/s */
static volatile uint32_t usb_cmd_ms = 0;
static volatile uint8_t  usb_seen   = 0;
static char              usb_line[64];
static volatile uint8_t  usb_len = 0;
static char              usb_ready[64];
static volatile uint8_t  usb_ready_flag = 0;
static volatile uint32_t usb_bad = 0;           /* reddedilen bozuk satir sayisi */
static char              usb_tx[96];

/* --- Encoder ve hiz --- */
static volatile int32_t enc_l_total = 0, enc_r_total = 0;
static uint32_t         tim2_last = 0;
static uint16_t         tim3_last = 0;
static int32_t          dl_buf[VEL_N] = {0}, dr_buf[VEL_N] = {0};
static int              vel_i = 0;
static volatile float   vel_l = 0.0f, vel_r = 0.0f;   /* m/s */

/* --- Kontrol --- */
static float          ref_l = 0.0f, ref_r = 0.0f;
static float          integ_l = 0.0f, integ_r = 0.0f;
static volatile float u_l = 0.0f, u_r = 0.0f;

/* --- Odometri --- */
static volatile float odom_x = 0.0f, odom_y = 0.0f, odom_th = 0.0f;   /* m, m, rad */

/* --- Bluetooth telemetri --- */
static char tx_buf[96];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM6_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ================= Yardimci ================= */
static float clampf(float x, float lim)
{
  if (x >  lim) return  lim;
  if (x < -lim) return -lim;
  return x;
}

static float slew(float now, float target, float step)
{
  if (target > now + step) return now + step;
  if (target < now - step) return now - step;
  return target;
}

/* ================= Motor ================= */
/* side: 0 = sol, 1 = sag.  duty: -1.0 (geri) ... +1.0 (ileri) */
static void motor_set(int side, float duty)
{
  duty *= (side == 0) ? (float)MOTOR_L_SIGN : (float)MOTOR_R_SIGN;
  duty = clampf(duty, DUTY_LIMIT);
  uint32_t ccr    = (uint32_t)((duty >= 0.0f ? duty : -duty) * PWM_MAX);
  uint32_t ch_fwd = (side == 0) ? TIM_CHANNEL_1 : TIM_CHANNEL_3;  /* RPWM */
  uint32_t ch_rev = (side == 0) ? TIM_CHANNEL_2 : TIM_CHANNEL_4;  /* LPWM */

  if (duty >= 0.0f) {
    __HAL_TIM_SET_COMPARE(&htim1, ch_rev, 0);
    __HAL_TIM_SET_COMPARE(&htim1, ch_fwd, ccr);
  } else {
    __HAL_TIM_SET_COMPARE(&htim1, ch_fwd, 0);
    __HAL_TIM_SET_COMPARE(&htim1, ch_rev, ccr);
  }
}

/* ================= Komutlar ================= */
static int is_move_cmd(char c)
{
  switch (c) {
    case 'F': case 'B': case 'L': case 'R':
    case 'G': case 'I': case 'H': case 'J': case 'S':
      return 1;
    default:
      return 0;
  }
}

/* Bluetooth harfini tekerlek hedef hizlarina (m/s) cevir */
static void apply_command(char c)
{
  float s = speed;
  switch (c) {
    case 'F': target_l =  s;         target_r =  s;         break; /* ileri      */
    case 'B': target_l = -s;         target_r = -s;         break; /* geri       */
    case 'L': target_l = -s;         target_r =  s;         break; /* sola don   */
    case 'R': target_l =  s;         target_r = -s;         break; /* saga don   */
    case 'G': target_l =  s * 0.4f;  target_r =  s;         break; /* ileri-sol  */
    case 'I': target_l =  s;         target_r =  s * 0.4f;  break; /* ileri-sag  */
    case 'H': target_l = -s * 0.4f;  target_r = -s;         break; /* geri-sol   */
    case 'J': target_l = -s;         target_r = -s * 0.4f;  break; /* geri-sag   */
    default:  target_l = 0.0f;       target_r = 0.0f;       break; /* dur        */
  }
}

/* ROS 2 hiz komutu (v: m/s, w: rad/s) -> tekerlek hedefleri (diferansiyel surus) */
static void apply_twist(float v, float w)
{
  target_l = v - w * (TRACK * 0.5f);
  target_r = v + w * (TRACK * 0.5f);
}

/* ================= Encoder, hiz ve odometri ================= */
/* 100 Hz */
static void encoder_update(void)
{
  uint32_t c2 = __HAL_TIM_GET_COUNTER(&htim2);
  int32_t  dl = (int32_t)(c2 - tim2_last) * LEFT_SIGN;
  tim2_last = c2;

  uint16_t c3 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
  int32_t  dr = (int32_t)(int16_t)(c3 - tim3_last) * RIGHT_SIGN;
  tim3_last = c3;

  enc_l_total += dl;
  enc_r_total += dr;

  /* hiz: 50 ms kayan pencere */
  dl_buf[vel_i] = dl;
  dr_buf[vel_i] = dr;
  vel_i = (vel_i + 1) % VEL_N;
  int32_t sl = 0, sr = 0;
  for (int i = 0; i < VEL_N; i++) { sl += dl_buf[i]; sr += dr_buf[i]; }
  vel_l = (float)sl * M_PER_COUNT / (VEL_N * 0.01f);
  vel_r = (float)sr * M_PER_COUNT / (VEL_N * 0.01f);

  /* odometri: diferansiyel surus, orta nokta yontemi */
  float ds_l = (float)dl * M_PER_COUNT;
  float ds_r = (float)dr * M_PER_COUNT;
  float ds   = 0.5f * (ds_r + ds_l);
  float dth  = (ds_r - ds_l) / TRACK;
  float tm   = odom_th + 0.5f * dth;
  odom_x  += ds * cosf(tm);
  odom_y  += ds * sinf(tm);
  odom_th += dth;
  if (odom_th >  3.14159265f) odom_th -= 6.2831853f;
  if (odom_th < -3.14159265f) odom_th += 6.2831853f;
}

/* ================= Hiz kontrolu ================= */
/* Tek tekerlek: PI + feedforward. ref ve vel m/s, cikis PWM (-1..1) */
static float wheel_pi(float ref, float vel, float *integ)
{
  if (ref == 0.0f) {          /* hedef sifir: motoru birak, integrali sifirla */
    *integ = 0.0f;
    return 0.0f;
  }
  float e  = ref - vel;
  float av = (vel >= 0.0f) ? vel : -vel;

  /* kalkista integral sismesini onle: tekerlek donmeye baslayinca biriktir */
  if (av >= V_STATIC) {
    *integ += KI * e * CTRL_DT;
    if (*integ >  I_LIMIT) *integ =  I_LIMIT;
    if (*integ < -I_LIMIT) *integ = -I_LIMIT;
  }

  /* surtunme: hiz 0 iken U0_STATIC, V_STATIC'e kadar kademeli U0_KIN'e iner */
  float k  = (av < V_STATIC) ? (1.0f - av / V_STATIC) : 0.0f;
  float u0 = U0_KIN + (U0_STATIC - U0_KIN) * k;

  float ff = 0.0f;
  if (ref >  0.005f) ff =  u0 + KFF * ref;
  if (ref < -0.005f) ff = -u0 + KFF * ref;

  return ff + KP * e + *integ;
}

/* Hizli mod: hedef hizi (0..1.2 m/s) dogrudan PWM'e cevir (0.5..1.0) */
static float fast_duty(float t)
{
  if (t == 0.0f) return 0.0f;
  float m = (t > 0.0f) ? t : -t;
  float d = 0.5f + 0.5f * (m / 1.2f);
  if (d > 1.0f) d = 1.0f;
  return (t > 0.0f) ? d : -d;
}

/* 100 Hz: secili moda gore motorlari sur */
static void control_update(void)
{
  if (fast_mode) {
    u_l = slew(u_l, fast_duty(target_l), FAST_RAMP);
    u_r = slew(u_r, fast_duty(target_r), FAST_RAMP);
    ref_l = vel_l;  ref_r = vel_r;           /* PID'ye donuste sicrama olmasin */
    integ_l = 0.0f; integ_r = 0.0f;
  } else {
    ref_l = slew(ref_l, target_l, ACC_MAX * CTRL_DT);
    ref_r = slew(ref_r, target_r, ACC_MAX * CTRL_DT);
    u_l = wheel_pi(ref_l, vel_l, &integ_l);
    u_r = wheel_pi(ref_r, vel_r, &integ_r);

    /* senkron: bir teker hedefinden digerine gore fazla saparsa dengele */
    if (ref_l != 0.0f && ref_r != 0.0f) {
      float e_sync = (vel_l - ref_l) - (vel_r - ref_r);
      u_l -= KSYNC * e_sync;
      u_r += KSYNC * e_sync;
    }
  }
  motor_set(0, u_l);
  motor_set(1, u_r);
}

/* ================= USB protokolu (ROS 2) ================= */
/* '$' ile '*' arasindaki karakterlerin XOR'u */
static uint8_t nmea_xor(const char *s, int n)
{
  uint8_t x = 0;
  for (int i = 0; i < n; i++) x ^= (uint8_t)s[i];
  return x;
}

/* USB kesmesinden cagrilir (usbd_cdc_if.c -> CDC_Receive_FS): satirlari topla */
void amr_usb_rx(uint8_t *buf, uint32_t len)
{
  for (uint32_t i = 0; i < len; i++) {
    char c = (char)buf[i];
    if (c == '$') usb_len = 0;
    if (c == '\n' || c == '\r') {
      if (usb_len > 0 && !usb_ready_flag) {
        memcpy(usb_ready, usb_line, usb_len);
        usb_ready[usb_len] = '\0';
        usb_ready_flag = 1;
      }
      usb_len = 0;
    } else if (usb_len < sizeof(usb_line) - 1) {
      usb_line[usb_len++] = c;
    }
  }
}

/* Ana donguden cagrilir: satiri dogrula ve uygula */
static void usb_parse_line(const char *ln)
{
  if (ln[0] != '$') { usb_bad++; return; }
  const char *star = strchr(ln, '*');
  if (star == NULL) { usb_bad++; return; }
  int n = (int)(star - ln) - 1;
  uint8_t cs = (uint8_t)strtol(star + 1, NULL, 16);
  if (nmea_xor(ln + 1, n) != cs) { usb_bad++; return; }   /* bozuk satir: reddet */

  if (ln[1] == 'V' && ln[2] == ',') {
    char *p;
    long v = strtol(ln + 3, &p, 10);
    if (*p != ',') { usb_bad++; return; }
    long w = strtol(p + 1, NULL, 10);
    if (v >  1500) v =  1500;
    if (v < -1500) v = -1500;
    if (w >  6000) w =  6000;
    if (w < -6000) w = -6000;
    usb_v_mm   = (int32_t)v;
    usb_w_mrad = (int32_t)w;
    usb_cmd_ms = HAL_GetTick();
    usb_seen   = 1;
    fast_mode  = 0;                     /* ROS 2 her zaman PID modunda */
  } else if (ln[1] == 'Z') {
    odom_x = 0.0f; odom_y = 0.0f; odom_th = 0.0f;
  }
}

/* 50 Hz: odometriyi USB'den gonder */
static void usb_send_odom(void)
{
  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) return;
  char body[80];
  int n = snprintf(body, sizeof(body), "O,%lu,%ld,%ld,%ld,%ld,%ld",
                   (unsigned long)HAL_GetTick(),
                   (long)(odom_x * 1000.0f), (long)(odom_y * 1000.0f),
                   (long)(odom_th * 1000.0f),
                   (long)(vel_l * 1000.0f), (long)(vel_r * 1000.0f));
  if (n <= 0) return;
  int m = snprintf(usb_tx, sizeof(usb_tx), "$%s*%02X\r\n", body, nmea_xor(body, n));
  CDC_Transmit_FS((uint8_t *)usb_tx, (uint16_t)m);
}

/* ================= HAL geri cagirmalari ================= */
#ifdef __cplusplus
extern "C" {
#endif
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3) {
    char c = (char)rx_byte;
    if (c >= '0' && c <= '9') {
      speed = 0.30f + (float)(c - '0') * 0.08f;   /* 0.30 ... 1.02 m/s */
    } else if (c == 'q') {
      speed = 1.20f;
    } else if (c == 'X') {
      fast_mode = 1;                              /* hizli mod */
    } else if (c == 'x') {
      fast_mode = 0;                              /* PID modu */
    } else if (c == 'Z') {
      odom_x = 0.0f; odom_y = 0.0f; odom_th = 0.0f;
    } else if (is_move_cmd(c)) {
      last_cmd    = c;
      last_cmd_ms = HAL_GetTick();
    }
    HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3) {
    HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6) {
    encoder_update();
    control_update();
  }
}
#ifdef __cplusplus
}
#endif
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
  MX_TIM1_Init();
  MX_USART3_UART_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM6_Init();
  MX_USB_DEVICE_Init();

  /* USER CODE BEGIN 2 */
  /* PWM: dort kanal, motorlar durur halde baslar */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
  motor_set(0, 0.0f);
  motor_set(1, 0.0f);

  /* Bluetooth komutlari */
  HAL_UART_Receive_IT(&huart3, &rx_byte, 1);

  /* Encoder'lar */
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  tim2_last = __HAL_TIM_GET_COUNTER(&htim2);
  tim3_last = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);

  /* 100 Hz kontrol dongusu */
  HAL_TIM_Base_Start_IT(&htim6);

  uint32_t t_tx   = HAL_GetTick();
  uint32_t t_odom = HAL_GetTick();
  HAL_UART_Transmit(&huart3, (uint8_t *)"BOOT\r\n", 6, 50);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

	    /* USER CODE BEGIN 3 */
	    /* Bluetooth alimi her zaman acik kalsin */
	    if (huart3.RxState == HAL_UART_STATE_READY) {
	      HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
	    }

	    /* USB'den gelen satiri isle */
	    if (usb_ready_flag) {
	      char ln[64];
	      strncpy(ln, usb_ready, sizeof(ln) - 1);
	      ln[sizeof(ln) - 1] = '\0';
	      usb_ready_flag = 0;
	      usb_parse_line(ln);
	    }

	    /* Komut kaynagi: once ROS 2 (USB), yoksa telefon (Bluetooth) */
	    uint32_t now = HAL_GetTick();
	    if (usb_seen && (now - usb_cmd_ms) < USB_TIMEOUT_MS) {
	      apply_twist((float)usb_v_mm * 0.001f, (float)usb_w_mrad * 0.001f);
	    } else if (now - last_cmd_ms <= CMD_TIMEOUT_MS) {
	      apply_command(last_cmd);
	    } else {
	      apply_command('S');
	    }

	    /* 50 Hz: USB odometri */
	    if (now - t_odom >= ODOM_PERIOD_MS) {
	      t_odom = now;
	      usb_send_odom();
	    }

	    /* 5 Hz: Bluetooth telemetri */
	    if (now - t_tx >= 200 && huart3.gState == HAL_UART_STATE_READY) {
	      t_tx = now;
	      int n = snprintf(tx_buf, sizeof(tx_buf),
	                       "X=%d Y=%d A=%d | VL=%d VR=%d | U=%lu\r\n",
	                       (int)(odom_x * 1000), (int)(odom_y * 1000),
	                       (int)(odom_th * 57.2958f),
	                       (int)(vel_l * 1000), (int)(vel_r * 1000),
	                       (unsigned long)usb_bad);
	      HAL_UART_Transmit_IT(&huart3, (uint8_t *)tx_buf, (uint16_t)n);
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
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
  htim1.Init.Period = 8399;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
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
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 8;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 8;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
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
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 8;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 8;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 8399;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 99;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 9600;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
