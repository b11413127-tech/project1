/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Joystick + buttons + MPU6050 -> LPUART1 (ST-LINK VCP)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

UART_HandleTypeDef hlpuart1;
I2C_HandleTypeDef hi2c1;


/* USER CODE BEGIN PV */
/* I2C timing for 170 MHz kernel clock.
   100 kHz is the safe default (verified with the MPU6050).
   The 400 kHz value is faster for the OLED but less tolerant of long wires. */
#define I2C_TIMING_400K  0x20602759
#define I2C_TIMING_100K  0x90424A59
#define I2C_TIMING       I2C_TIMING_100K
static uint32_t last_rx_tick = 0;
static uint16_t mpu_fail = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_LPUART1_UART_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */
static void Buttons_GPIO_Init(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint16_t read_adc(uint32_t channel)
{
  ADC_ChannelConfTypeDef sConfig = {0};
  sConfig.Channel = channel;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  HAL_ADC_ConfigChannel(&hadc1, &sConfig);

  HAL_ADC_Start(&hadc1);
  HAL_ADC_PollForConversion(&hadc1, 10);
  uint16_t v = (uint16_t)HAL_ADC_GetValue(&hadc1);
  HAL_ADC_Stop(&hadc1);
  return v;
}

/* Button mask: pressed = 1
   bit0 A (PB5)   bit1 Y (PB4)    bit2 RT (PB10)
   bit3 LT (PA8)  bit4 B (PA9)    bit5 Start (PB0, joystick SW)
   bit6 RB (PC7)  bit7 X (PB6) */
static uint8_t read_buttons(void)
{
  uint8_t m = 0;
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5)  == GPIO_PIN_RESET) m |= 0x01;
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4)  == GPIO_PIN_RESET) m |= 0x02;
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_RESET) m |= 0x04;
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8)  == GPIO_PIN_RESET) m |= 0x08;
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9)  == GPIO_PIN_RESET) m |= 0x10;
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0)  == GPIO_PIN_RESET) m |= 0x20;
  if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7)  == GPIO_PIN_RESET) m |= 0x40;
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6)  == GPIO_PIN_RESET) m |= 0x80;
  return m;
}
/* ---- MPU6050 (GY-521, AD0 = GND -> 7-bit address 0x68) ---- */
#define MPU_ADDR  (0x68 << 1)

static uint8_t mpu_ok = 0;

static uint8_t mpu_write_reg(uint8_t reg, uint8_t val)
{
  return (HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                            &val, 1, 50) == HAL_OK);
}

static void mpu_setup(void)
{
  mpu_ok = mpu_write_reg(0x6B, 0x01);   /* wake up, clock = gyro X PLL */
  if (mpu_ok)
  {
    mpu_write_reg(0x1A, 0x03);          /* digital low-pass ~44 Hz */
    mpu_write_reg(0x1B, 0x08);          /* gyro  +-500 dps (65.5 LSB/dps) */
    mpu_write_reg(0x1C, 0x00);          /* accel +-2 g (16384 LSB/g) */
  }
}

static void mpu_init(void)
{
  HAL_Delay(100);                       /* power-up time */
  mpu_setup();
}

/* returns 1 on success; v[0..2] = accel xyz, v[3..5] = gyro xyz (raw) */
static uint8_t mpu_read(int16_t v[6])
{
  uint8_t b[14];
  if (!mpu_ok) return 0;
  if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, 0x3B, I2C_MEMADD_SIZE_8BIT,
                       b, 14, 20) != HAL_OK) return 0;
  v[0] = (int16_t)((b[0]  << 8) | b[1]);
  v[1] = (int16_t)((b[2]  << 8) | b[3]);
  v[2] = (int16_t)((b[4]  << 8) | b[5]);
  /* b[6], b[7] = temperature, skipped */
  v[3] = (int16_t)((b[8]  << 8) | b[9]);
  v[4] = (int16_t)((b[10] << 8) | b[11]);
  v[5] = (int16_t)((b[12] << 8) | b[13]);
  return 1;
}
/* ---- SSD1306 / SH1106 OLED 128x64 (I2C, 7-bit address 0x3C) ---- */
#define OLED_ADDR  (0x3C << 1)
/* Column offset: 2 for SH1106 controllers (most 1.3" modules), 0 for SSD1306.
   If the picture is shifted by 2 pixels or has a garbage column, change it. */
#define OLED_COL_OFFSET  2

static uint8_t oled_ok = 0;
static uint8_t oled_fail = 0;
static uint8_t fb[8 * 128];
static uint8_t shadow[8 * 128];
static uint8_t oled_page_rr = 0;

/* 5x7 font, ASCII 0x20 (space) .. 0x5A ('Z'), uppercase only */
static const uint8_t font5x7[59][5] = {
  {0x00,0x00,0x00,0x00,0x00}, /* space */
  {0x00,0x00,0x5F,0x00,0x00}, /* ! */
  {0x00,0x07,0x00,0x07,0x00}, /* " */
  {0x14,0x7F,0x14,0x7F,0x14}, /* # */
  {0x24,0x2A,0x7F,0x2A,0x12}, /* $ */
  {0x23,0x13,0x08,0x64,0x62}, /* % */
  {0x36,0x49,0x55,0x22,0x50}, /* & */
  {0x00,0x05,0x03,0x00,0x00}, /* ' */
  {0x00,0x1C,0x22,0x41,0x00}, /* ( */
  {0x00,0x41,0x22,0x1C,0x00}, /* ) */
  {0x08,0x2A,0x1C,0x2A,0x08}, /* * */
  {0x08,0x08,0x3E,0x08,0x08}, /* + */
  {0x00,0x50,0x30,0x00,0x00}, /* , */
  {0x08,0x08,0x08,0x08,0x08}, /* - */
  {0x00,0x60,0x60,0x00,0x00}, /* . */
  {0x20,0x10,0x08,0x04,0x02}, /* / */
  {0x3E,0x51,0x49,0x45,0x3E}, /* 0 */
  {0x00,0x42,0x7F,0x40,0x00}, /* 1 */
  {0x42,0x61,0x51,0x49,0x46}, /* 2 */
  {0x21,0x41,0x45,0x4B,0x31}, /* 3 */
  {0x18,0x14,0x12,0x7F,0x10}, /* 4 */
  {0x27,0x45,0x45,0x45,0x39}, /* 5 */
  {0x3C,0x4A,0x49,0x49,0x30}, /* 6 */
  {0x01,0x71,0x09,0x05,0x03}, /* 7 */
  {0x36,0x49,0x49,0x49,0x36}, /* 8 */
  {0x06,0x49,0x49,0x29,0x1E}, /* 9 */
  {0x00,0x36,0x36,0x00,0x00}, /* : */
  {0x00,0x56,0x36,0x00,0x00}, /* ; */
  {0x08,0x14,0x22,0x41,0x00}, /* < */
  {0x14,0x14,0x14,0x14,0x14}, /* = */
  {0x00,0x41,0x22,0x14,0x08}, /* > */
  {0x02,0x01,0x51,0x09,0x06}, /* ? */
  {0x32,0x49,0x79,0x41,0x3E}, /* @ */
  {0x7E,0x11,0x11,0x11,0x7E}, /* A */
  {0x7F,0x49,0x49,0x49,0x36}, /* B */
  {0x3E,0x41,0x41,0x41,0x22}, /* C */
  {0x7F,0x41,0x41,0x22,0x1C}, /* D */
  {0x7F,0x49,0x49,0x49,0x41}, /* E */
  {0x7F,0x09,0x09,0x09,0x01}, /* F */
  {0x3E,0x41,0x49,0x49,0x7A}, /* G */
  {0x7F,0x08,0x08,0x08,0x7F}, /* H */
  {0x00,0x41,0x7F,0x41,0x00}, /* I */
  {0x20,0x40,0x41,0x3F,0x01}, /* J */
  {0x7F,0x08,0x14,0x22,0x41}, /* K */
  {0x7F,0x40,0x40,0x40,0x40}, /* L */
  {0x7F,0x02,0x0C,0x02,0x7F}, /* M */
  {0x7F,0x04,0x08,0x10,0x7F}, /* N */
  {0x3E,0x41,0x41,0x41,0x3E}, /* O */
  {0x7F,0x09,0x09,0x09,0x06}, /* P */
  {0x3E,0x41,0x51,0x21,0x5E}, /* Q */
  {0x7F,0x09,0x19,0x29,0x46}, /* R */
  {0x46,0x49,0x49,0x49,0x31}, /* S */
  {0x01,0x01,0x7F,0x01,0x01}, /* T */
  {0x3F,0x40,0x40,0x40,0x3F}, /* U */
  {0x1F,0x20,0x40,0x20,0x1F}, /* V */
  {0x3F,0x40,0x38,0x40,0x3F}, /* W */
  {0x63,0x14,0x08,0x14,0x63}, /* X */
  {0x07,0x08,0x70,0x08,0x07}, /* Y */
  {0x61,0x51,0x49,0x45,0x43}  /* Z */
};

static uint8_t oled_cmds(const uint8_t *c, uint16_t n)
{
  return (HAL_I2C_Mem_Write(&hi2c1, OLED_ADDR, 0x00, I2C_MEMADD_SIZE_8BIT,
                            (uint8_t *)c, n, 50) == HAL_OK);
}

static void oled_setup(void)
{
  static const uint8_t seq[] = {
    0xAE,             /* display off */
    0xD5, 0x80,       /* clock divide */
    0xA8, 0x3F,       /* multiplex 1/64 */
    0xD3, 0x00,       /* display offset */
    0x40,             /* start line 0 */
    0x8D, 0x14,       /* charge pump on */
    0xA1,             /* segment remap */
    0xC8,             /* COM scan direction */
    0xDA, 0x12,       /* COM pins */
    0x81, 0xCF,       /* contrast */
    0xD9, 0xF1,       /* pre-charge */
    0xDB, 0x40,       /* VCOMH */
    0xA4,             /* resume from RAM */
    0xA6,             /* normal (not inverted) */
    0xAF              /* display on */
  };
  oled_ok = oled_cmds(seq, sizeof(seq));
  oled_fail = 0;
  memset(shadow, 0xFF, sizeof(shadow));   /* force a full redraw */
}

static void oled_init(void)
{
  HAL_Delay(100);
  oled_setup();
}

/* send at most one changed page per call, so the main loop stays fast */
static void oled_flush_one_page(void)
{
  if (!oled_ok) return;
  for (uint8_t i = 0; i < 8; i++)
  {
    uint8_t p = (oled_page_rr + i) & 7;
    if (memcmp(&fb[p * 128], &shadow[p * 128], 128) != 0)
    {
      /* page addressing: works on both SSD1306 and SH1106 */
      uint8_t win[3] = {
        (uint8_t)(0xB0 | p),                          /* page */
        (uint8_t)(OLED_COL_OFFSET & 0x0F),            /* column low nibble */
        (uint8_t)(0x10 | (OLED_COL_OFFSET >> 4))      /* column high nibble */
      };
      uint8_t ok = oled_cmds(win, sizeof(win)) &&
                   (HAL_I2C_Mem_Write(&hi2c1, OLED_ADDR, 0x40, I2C_MEMADD_SIZE_8BIT,
                                      &fb[p * 128], 128, 100) == HAL_OK);
      if (ok)
      {
        memcpy(&shadow[p * 128], &fb[p * 128], 128);
        oled_fail = 0;
      }
      else if (++oled_fail > 5)
      {
        oled_ok = 0;                      /* give up, keep the gamepad running */
      }
      oled_page_rr = (p + 1) & 7;
      return;
    }
  }
}

/* draw text into the frame buffer, returns the column after the last char */
static uint8_t oled_text(uint8_t page, uint8_t col, const char *str, uint8_t inv)
{
  while (*str && col <= 122)
  {
    char c = *str++;
    if (c < 0x20 || c > 0x5A) c = ' ';
    for (uint8_t k = 0; k < 6; k++)
    {
      uint8_t b = (k < 5) ? font5x7[c - 0x20][k] : 0x00;
      fb[page * 128 + col + k] = inv ? (uint8_t)~b : b;
    }
    col += 6;
  }
  return col;
}

static void oled_button(uint8_t page, uint8_t *col, const char *name, uint8_t on)
{
  char cell[8];
  snprintf(cell, sizeof(cell), " %s ", name);
  *col = oled_text(page, *col, cell, on) + 6;
}

static void oled_render(uint8_t linked, uint8_t mask)
{
  uint8_t c;
  memset(fb, 0, sizeof(fb));

  oled_text(0, 0, "TAKES TWO PAD", 0);
  oled_text(1, 0, linked ? "PC: LINKED" : "PC: WAITING...", 0);
  oled_text(2, 0, mpu_ok ? "MPU: OK" : "MPU: NONE", 0);

  c = 0;
  oled_button(4, &c, "A",  mask & 0x01);
  oled_button(4, &c, "Y",  mask & 0x02);
  oled_button(4, &c, "B",  mask & 0x10);
  oled_button(4, &c, "RB", mask & 0x40);

  c = 0;
  oled_button(6, &c, "LT", mask & 0x08);
  oled_button(6, &c, "RT", mask & 0x04);
  oled_button(6, &c, "ST", mask & 0x20);
  oled_button(6, &c, "X",  mask & 0x80);
}
/* ---- I2C bus recovery: runs when the MPU6050 stops answering ----
   A loose wire can leave a slave holding SDA low. Pulse SCL 9 times, send a
   STOP, then re-initialise the I2C peripheral, the MPU6050 and the OLED. */
static void i2c_bus_clear(void)
{
  GPIO_InitTypeDef g = {0};

  HAL_I2C_DeInit(&hi2c1);
  __HAL_RCC_GPIOB_CLK_ENABLE();

  g.Mode = GPIO_MODE_OUTPUT_OD;
  g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Pin = GPIO_PIN_8 | GPIO_PIN_9;            /* PB8 = SCL, PB9 = SDA */
  HAL_GPIO_Init(GPIOB, &g);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);

  for (uint8_t i = 0; i < 9; i++)
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
    for (volatile uint32_t d = 0; d < 3000; d++) { }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    for (volatile uint32_t d = 0; d < 3000; d++) { }
  }

  /* STOP condition: SDA low -> high while SCL is high */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
  for (volatile uint32_t d = 0; d < 3000; d++) { }
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
  for (volatile uint32_t d = 0; d < 3000; d++) { }
}

static void i2c_recover(void)
{
  i2c_bus_clear();
  MX_I2C1_Init();
  mpu_setup();
  oled_setup();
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

  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_LPUART1_UART_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  Buttons_GPIO_Init();
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
  mpu_init();
  oled_init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint16_t x = read_adc(ADC_CHANNEL_1);   /* PA0 */
    uint16_t y = read_adc(ADC_CHANNEL_2);   /* PA1 */
    uint16_t rx = read_adc(ADC_CHANNEL_7);  /* PC1 (A4): right stick X */
    uint16_t ry = read_adc(ADC_CHANNEL_6);  /* PC0 (A5): right stick Y */
    uint8_t mask = read_buttons();

    int16_t m[6] = {0, 0, 0, 0, 0, 0};      /* all zero = MPU6050 not read */
    if (mpu_read(m))
    {
      mpu_fail = 0;
    }
    else if (++mpu_fail >= 60)              /* about 1 s of failures */
    {
      mpu_fail = 0;
      i2c_recover();                        /* also lets a late-connected MPU6050 start working */
    }

    char buf[100];
    int n = snprintf(buf, sizeof(buf), "J,%u,%u,%u,%d,%d,%d,%d,%d,%d,%u,%u\n",
                     x, y, mask, m[0], m[1], m[2], m[3], m[4], m[5], rx, ry);
    HAL_UART_Transmit(&hlpuart1, (uint8_t *)buf, n, 100);

    /* PC keep-alive: bridge.py sends one byte every 0.5 s */
    if (__HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_ORE))
    {
      __HAL_UART_CLEAR_OREFLAG(&hlpuart1);
    }
    if (__HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_RXNE))
    {
      (void)(hlpuart1.Instance->RDR);
      last_rx_tick = HAL_GetTick();
    }
    uint8_t linked = (last_rx_tick != 0) && ((HAL_GetTick() - last_rx_tick) < 1500);

    oled_render(linked, mask);
    oled_flush_one_page();
    HAL_Delay(2);
    /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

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
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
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

  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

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
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function (PB8 = SCL, PB9 = SDA, ~100 kHz at 170 MHz)
  */
static void MX_I2C1_Init(void)
{
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = I2C_TIMING;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief LPUART1 Initialization Function
  */
static void MX_LPUART1_UART_Init(void)
{

  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 115200;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&hlpuart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&hlpuart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin : PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* All button pins are configured here, so this file works even if the
   .ioc has not been updated. Inputs with internal pull-up, pressed = low. */
static void Buttons_GPIO_Init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;

  /* GPIOB: PB0 (Start), PB4 (Y), PB5 (A), PB6 (X), PB10 (RT) */
  g.Pin = GPIO_PIN_0 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_10;
  HAL_GPIO_Init(GPIOB, &g);

  /* GPIOC: PC7 (RB) */
  g.Pin = GPIO_PIN_7;
  HAL_GPIO_Init(GPIOC, &g);

  /* GPIOA: PA8 (LT), PA9 (B) */
  g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  HAL_GPIO_Init(GPIOA, &g);

  /* Right stick (second joystick): PC0 / PC1 as analog inputs */
  g.Mode = GPIO_MODE_ANALOG;
  g.Pull = GPIO_NOPULL;
  g.Pin = GPIO_PIN_0 | GPIO_PIN_1;
  HAL_GPIO_Init(GPIOC, &g);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */

  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
