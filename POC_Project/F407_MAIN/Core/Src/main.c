/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : MAIN Node
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "i2c-lcd.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
CAN_HandleTypeDef hcan1;
I2C_HandleTypeDef hi2c1;
UART_HandleTypeDef huart2;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* USER CODE BEGIN PV */
#define CAN_ID_MAIN_TO_ABS       0x111u
#define CAN_ID_ABS_TO_MAIN       0x121u
#define CAN_ID_AIRBAG_TO_MAIN    0x122u

#define UART_PRINT_TIMEOUT_MS    100U
#define ADC_POLL_TIMEOUT_MS      10U
#define TASK_PERIOD_MS           100U

#define LCD_ROW_LEN              16U
#define LCD_BUF_LEN              17U

#define LCD_BLANK_LINE            "                "
#define LCD_DANGER_LINE           "AIRBAG: DANGER "
#define LCD_SAFE_LINE             "AIRBAG: SAFE   "
#define LCD_BRAKE_LINE            "   Car Braked   "

#define BUTTON_PRESSED           1U
#define BUTTON_RELEASED          0U

#define MOVAVG_OLD_WEIGHT        3U
#define MOVAVG_DIVISOR           4U
#define DISPLAY_ZERO_THRESHOLD   2U

char buff[128];

CAN_FilterTypeDef sFilterConfig;
CAN_RxHeaderTypeDef RxHeader;
uint8_t RxData[8];

CAN_TxHeaderTypeDef TxHeader;
uint32_t TxMailbox;
uint8_t TxDataABS[8] = {0u};

//
volatile uint32_t adc_val = 0u;
volatile uint8_t sw1 = 0u;     // brake
volatile uint8_t sw2 = 0u;      // direction
volatile uint8_t dir_sw = 0u;   // 0=FWD, 1=REV


volatile uint8_t abs1 = 0u;
volatile uint8_t abs2 = 0u;
volatile uint8_t abs3 = 0u;

volatile uint8_t airbag1 = 0u;
volatile uint8_t airbag2 = 0u;
volatile uint8_t airbag3 = 0u;

//flags
volatile uint8_t abs_new_data = 0u;
volatile uint8_t airbag_new_data = 0u;
volatile uint8_t emergency_stop = 0u;

uint8_t main_to_abs_cnt = 0u;

char lcd_row0[17];
char lcd_row1[17];
uint8_t blink_state = 0u;
uint16_t sim_speed = 0u;

uint8_t speed_left_cmps = 0U;
uint8_t speed_right_cmps = 0U;
uint8_t speed_avg_cmps = 0U;
uint8_t speed_display = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
void mPrint(const char *format, ...);
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan);

void Read_Local_Inputs(void);
void Send_Command_To_ABS(void);

void Print_ABS_RX(void);
void Print_AIRBAG_RX(void);
void Update_LCD(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void mPrint(const char * format, ...)
{
    va_list args;
    int32_t len;

    (void)memset((void *)buff, 0, sizeof(buff));

    va_start(args, format);
    len = (int32_t)vsnprintf(buff, sizeof(buff), format, args);
    va_end(args);

    if (len > 0)
    {
        uint16_t tx_len;

        if (len >= (int32_t)sizeof(buff))
        {
            tx_len = (uint16_t)(sizeof(buff) - 1U);
        }
        else
        {
            tx_len = (uint16_t)len;
        }

        (void)HAL_UART_Transmit(&huart2, (uint8_t *)buff, tx_len, UART_PRINT_TIMEOUT_MS);
    }
    else{}
}

void Read_Local_Inputs(void)
{
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10u);
    adc_val = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);

    sw1 = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_10) == GPIO_PIN_RESET) ? 1u : 0u;  // brake
    sw2 = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_12) == GPIO_PIN_RESET) ? 1u : 0u;  // dir
    dir_sw = sw2;
}

void Send_Command_To_ABS(void)
{
    uint32_t adc_to_send;
    uint8_t brake_to_send;
    uint8_t dir_to_send;
    HAL_StatusTypeDef can_status;

    TxHeader.StdId = CAN_ID_MAIN_TO_ABS;
    TxHeader.ExtId = 0u;
    TxHeader.IDE   = CAN_ID_STD;
    TxHeader.RTR   = CAN_RTR_DATA;
    TxHeader.DLC   = 4u;
    TxHeader.TransmitGlobalTime = DISABLE;

    Read_Local_Inputs();

    adc_to_send   = adc_val;
    brake_to_send = sw1;
    dir_to_send   = sw2;

    //if airbag sent signal, force ABS to brake
    if (emergency_stop)
    {
        adc_to_send   = 0u;
        brake_to_send = 1u;
    }

    //ADC raw 12-bit
    TxDataABS[0] = (uint8_t)(adc_to_send & 0xFFu);         // low byte
    TxDataABS[1] = (uint8_t)((adc_to_send >> 8) & 0x0Fu);  // high nibble
    TxDataABS[2] = brake_to_send;                         // brake
    TxDataABS[3] = dir_to_send;                           // dir

    can_status = HAL_CAN_AddTxMessage(&hcan1, &TxHeader, TxDataABS, &TxMailbox);

    if (can_status == HAL_OK)
    {
        if (emergency_stop != 0U)
        {
            mPrint("[MAIN->ABS] EMERGENCY STOP | RAW=%02X %02X %02X %02X\r\n",
                   TxDataABS[0],
                   TxDataABS[1],
                   TxDataABS[2],
                   TxDataABS[3]);
        }
        else
        {
            mPrint("[MAIN TX ABS] ID=0x111 | ADC=%lu | BRAKE=%u | DIR=%u | RAW=%02X %02X %02X %02X\r\n",
                   adc_to_send,
                   brake_to_send,
                   dir_to_send,
                   TxDataABS[0],
                   TxDataABS[1],
                   TxDataABS[2],
                   TxDataABS[3]);
        }

        main_to_abs_cnt++;
    }
    else
    {
        mPrint("[MAIN TX ABS] FAIL | err=0x%08lX | free=%lu\r\n",
               HAL_CAN_GetError(&hcan1),
               HAL_CAN_GetTxMailboxesFreeLevel(&hcan1));
    }
}

void Print_ABS_RX(void)
{
    mPrint("[MAIN RX ABS] ID=0x121 | V1=%u cm/s | V2=%u cm/s | STATE=%u\r\n",
           abs1, abs2, abs3);
}

void Print_AIRBAG_RX(void)
{
    mPrint("[MAIN RX AIRBAG] ID=0x122 | AB1=%u | AB2=%u | AB3=%u\r\n",
           airbag1, airbag2, airbag3);
}

static void Update_Display_Speed(void)
{
    uint16_t avg_temp;
    uint16_t filt_temp;

    speed_left_cmps = abs1;
    speed_right_cmps = abs2;

    avg_temp = (uint16_t)speed_left_cmps + (uint16_t)speed_right_cmps;
    speed_avg_cmps = (uint8_t)(avg_temp / 2U);

    if (speed_avg_cmps < DISPLAY_ZERO_THRESHOLD)
    {
        speed_avg_cmps = 0U;
    }
    else{}

    filt_temp = ((uint16_t)speed_display * MOVAVG_OLD_WEIGHT) + (uint16_t)speed_avg_cmps;
    speed_display = (uint8_t)(filt_temp / MOVAVG_DIVISOR);

    if (speed_display < DISPLAY_ZERO_THRESHOLD)
    {
        speed_display = 0U;
    }
    else{}
}

void Update_LCD(void)
{
    int32_t ret0;
    int32_t ret1;
    const char * dir_text;

    Update_Display_Speed();

    if (emergency_stop != 0U)
    {
        if (blink_state != 0U)
        {
            ret0 = snprintf(lcd_row0, sizeof(lcd_row0), "%s", LCD_DANGER_LINE);
        }
        else
        {
            ret0 = snprintf(lcd_row0, sizeof(lcd_row0), "%s", LCD_BLANK_LINE);
        }

        if (blink_state == 0U)
        {
            blink_state = 1U;
        }
        else
        {
            blink_state = 0U;
        }
    }
    else
    {
        ret0 = snprintf(lcd_row0, sizeof(lcd_row0), "%s", LCD_SAFE_LINE);
        blink_state = 1U;
    }

    if (ret0 < 0)
    {
        (void)strncpy(lcd_row0, LCD_BLANK_LINE, sizeof(lcd_row0));
        lcd_row0[LCD_BUF_LEN - 1U] = '\0';
    }

    lcd_put_cur(0, 0);
    lcd_send_string(LCD_BLANK_LINE);
    lcd_put_cur(0, 0);
    lcd_send_string(lcd_row0);

    if (emergency_stop != 0U)
    {
        ret1 = snprintf(lcd_row1, sizeof(lcd_row1), "%s", LCD_BRAKE_LINE);
    }
    else
    {
        if (dir_sw == 0U)
        {
            dir_text = "FWD";
        }
        else
        {
            dir_text = "REV";
        }

        ret1 = snprintf(lcd_row1, sizeof(lcd_row1), "D:%-3s V:%3u cm/s",
                        dir_text,
                        speed_display);
    }

    if (ret1 < 0)
    {
        (void)strncpy(lcd_row1, LCD_BLANK_LINE, sizeof(lcd_row1));
        lcd_row1[LCD_BUF_LEN - 1U] = '\0';
    }

    lcd_put_cur(1, 0);
    lcd_send_string(LCD_BLANK_LINE);
    lcd_put_cur(1, 0);
    lcd_send_string(lcd_row1);
}

//callback func for can
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef * hcan)
{
    HAL_StatusTypeDef rx_status;

    rx_status = HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &RxHeader, RxData);

    if (rx_status == HAL_OK)
    {
        if (RxHeader.IDE == CAN_ID_STD)
        {
            switch (RxHeader.StdId)
            {
                case CAN_ID_ABS_TO_MAIN:
                {
                    if (RxHeader.DLC >= 3U)
                    {
                        abs1 = RxData[0];
                        abs2 = RxData[1];
                        abs3 = RxData[2];
                        abs_new_data = 1U;
                    }
                    else{}
                    break;
                }

                case CAN_ID_AIRBAG_TO_MAIN:
                {
                    if (RxHeader.DLC >= 1U)
                    {
                        airbag1 = RxData[0];

                        if (RxHeader.DLC >= 2U)
                        {
                            airbag2 = RxData[1];
                        }
                        else
                        {
                            airbag2 = 0U;
                        }

                        if (RxHeader.DLC >= 3U)
                        {
                            airbag3 = RxData[2];
                        }
                        else
                        {
                            airbag3 = 0U;
                        }

                        if (airbag1 > 0U)
                        {
                            emergency_stop = 1U;
                        }
                        else
                        {
                            emergency_stop = 0U;
                        }

                        airbag_new_data = 1U;
                    }
                    else{}
                    break;
                }

                default:
                {
                    break;
                }
            }
        }
        else{}
    }
    else{}
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_CAN1_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();

  /* USER CODE BEGIN 2 */
  TxHeader.IDE = CAN_ID_STD;
  TxHeader.RTR = CAN_RTR_DATA;
  TxHeader.DLC = 4;
  TxHeader.TransmitGlobalTime = DISABLE;

  mPrint("\r\n=============================\r\n");
  mPrint("BOOT OK\r\n");
  mPrint("UART2 OK\r\n");

  sFilterConfig.FilterBank = 0;
  sFilterConfig.FilterMode = CAN_FILTERMODE_IDLIST;
  sFilterConfig.FilterScale = CAN_FILTERSCALE_16BIT;
  sFilterConfig.FilterFIFOAssignment = CAN_FILTER_FIFO1;
  sFilterConfig.FilterActivation = CAN_FILTER_ENABLE;
  sFilterConfig.SlaveStartFilterBank = 14;

  //IDLIST
  sFilterConfig.FilterIdHigh      = (CAN_ID_ABS_TO_MAIN << 5);     //0x121
  sFilterConfig.FilterIdLow       = (CAN_ID_AIRBAG_TO_MAIN << 5);  //0x122
  sFilterConfig.FilterMaskIdHigh  = 0x0000;
  sFilterConfig.FilterMaskIdLow   = 0x0000;

  if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK)
  {
      mPrint("CAN Filter Config FAIL\r\n");
      Error_Handler();
  }
  mPrint("CAN Filter Config OK\r\n");

  if (HAL_CAN_Start(&hcan1) != HAL_OK)
  {
      mPrint("CAN Start FAIL\r\n");
      Error_Handler();
  }
  mPrint("CAN Start OK\r\n");

  if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING) != HAL_OK)
  {
      mPrint("CAN Notification FAIL\r\n");
      Error_Handler();
  }
  mPrint("CAN Notification OK\r\n");

  lcd_init();
  lcd_clear();
  Update_LCD();

  mPrint("MAIN READY | TX:0x111 | RX:0x121,0x122\r\n");
  mPrint("=============================\r\n\r\n");
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* Create the thread(s) */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* Start scheduler */
  osKernelStart();

  while (1)
  {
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

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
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
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 7;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_9TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* PC10, PC12 input pull-up */
  GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */
void StartDefaultTask(void *argument)
{
  (void)argument;

  for (;;)
  {
    Send_Command_To_ABS();

    if (abs_new_data != 0U)
    {
        abs_new_data = 0U;
        Print_ABS_RX();
    }
    else{}

    if (airbag_new_data != 0U)
    {
        airbag_new_data = 0U;
        Print_AIRBAG_RX();
    }
    else{}

    Update_LCD();

    (void)osDelay(TASK_PERIOD_MS);
  }
}
/* USER CODE END 4 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM7)
  {
    HAL_IncTick();
  }
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif
