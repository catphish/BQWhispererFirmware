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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CMD_SINGLE_DEVICE 0x80
#define CMD_BROADCAST 0xE0
#define CMD_WITH_RESPONSE 0x00
#define CMD_WITHOUT_RESPONSE 0x10

#define REG_CMD 0x02
#define REG_ADDR 0x0A
#define REG_DEV_CTRL 0x0C
#define REG_DEVCONFIG 0x0E
#define REG_COMCONFIG 0x10
#define REG_CBCONFIG 0x13
#define REG_CBENBL 0x14
#define REG_CTO 0x24

#define SYNC_SAMPLE 0x00
#define READ_SAMPLED_VALUES 0x20

#define MAX_MODULES 16

// Min absolute voltage to enable balancing.
// 44564 = 3.4V, 52428 = 4.0V, 53738 = 4.1V, 54525 = 4.16V
#define BALANCE_MIN 44564
// Min difference to enable balancing. 131 = 10mV
#define BALANCE_DIFF 20
// Number of cells per module to bleed simultaneously
#define MAX_BALANCE_CELLS 2

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
FDCAN_HandleTypeDef hfdcan1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

// Buffers for received data
uint8_t rx_data_buffer[128];

// Other global variables
uint8_t error_count = 0;
uint16_t balance_threshold = 0;
uint16_t cell_voltage[MAX_MODULES][16];
uint16_t aux_voltage[MAX_MODULES][8];
uint16_t balance_bitmap[MAX_MODULES];
uint32_t pack_voltage = 0;

// Variables for balancing process and reporting
uint16_t max_voltage;
uint16_t min_voltage;
uint16_t max_temperature;
uint16_t min_temperature;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// Calculate message CRC.
uint16_t crc16(uint8_t* message, uint8_t length) {
  uint16_t crc = 0;
  uint16_t j;
  while (length--) {
    crc ^= *message++;
    for (j = 0; j < 8; j++) {
      crc = (crc >> 1) ^ ((crc & 1) ? 0xa001 : 0);
    }
  }
  return crc;
}

// Send a command string
void send_command_broadcast_without_response(uint8_t reg, uint8_t* data, uint8_t length) {
  // Generate a full command with a header, target register and supplied data
  uint8_t command[length+2];
  command[0] = CMD_BROADCAST | CMD_WITHOUT_RESPONSE | length;
  command[1] = reg;
  for(int n=0; n<length; n++) command[n+2] = data[n];
  // Send full command
  HAL_UART_Transmit(&huart2, command, length + 2, 1000);

  // Calculate and send CRC16
  uint16_t crc = crc16(command, length+2);
  HAL_UART_Transmit(&huart2, (uint8_t*)&crc, 2, 1000);
}

// Send a command string
void send_command_directed_with_response(uint8_t target, uint8_t reg, uint8_t* data, uint8_t length) {
  // Generate a full command with a header, target register and supplied data
  uint8_t command[length+3];
  command[0] = CMD_SINGLE_DEVICE | CMD_WITH_RESPONSE | length;
  command[1] = target;
  command[2] = reg;
  for(int n=0; n<length; n++) command[n+3] = data[n];
  // Send full command
  HAL_UART_Transmit(&huart2, command, length + 3, 1000);

  // Calculate and send CRC16
  uint16_t crc = crc16(command, length+3);
  HAL_UART_Transmit(&huart2, (uint8_t*)&crc, 2, 1000);
}

// Send a command string
void send_command_directed_without_response(uint8_t target, uint8_t reg, uint8_t* data, uint8_t length) {
  // Generate a full command with a header, target register and supplied data
  uint8_t command[length+3];
  command[0] = CMD_SINGLE_DEVICE | CMD_WITHOUT_RESPONSE | length;
  command[1] = target;
  command[2] = reg;
  for(int n=0; n<length; n++) command[n+3] = data[n];
  // Send full command
  HAL_UART_Transmit(&huart2, command, length + 3, 1000);

  // Calculate and send CRC16
  uint16_t crc = crc16(command, length+3);
  HAL_UART_Transmit(&huart2, (uint8_t*)&crc, 2, 1000);
}

// Configure all daisychained packs with sequential addresses
void configure() {
	  // Enable Differential Interfaces
	  send_command_broadcast_without_response(REG_COMCONFIG, (uint8_t[]){0x10, 0xE0}, 2);
	  // Configure the bq76PL455A-Q1 device to use auto-addressing to select address
	  send_command_broadcast_without_response(REG_DEVCONFIG, (uint8_t[]){0x10}, 1);
	  // Configure the bq76PL455A-Q1 device to enter auto-address mode
	  send_command_broadcast_without_response(REG_DEV_CTRL, (uint8_t[]){0x08}, 1);
	  // Configure 16 devices with sequential addresses
	  for (int n = 0; n < 16; n++) {
		  send_command_broadcast_without_response(REG_ADDR, (uint8_t[]){n}, 1);
	  }
}

// Wake up the chain of devices by asserting WAKEUP pin for 10ms
void wakeup() {
  HAL_GPIO_WritePin(BQ_WAKE_GPIO_Port, BQ_WAKE_Pin, 1);
  HAL_Delay(10);
  HAL_GPIO_WritePin(BQ_WAKE_GPIO_Port, BQ_WAKE_Pin, 0);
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
  MX_USART1_UART_Init();
  MX_FDCAN1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  HAL_GPIO_WritePin(BQ_PWR_EN_GPIO_Port, BQ_PWR_EN_Pin, 1);
softreset:
  wakeup();
  HAL_Delay(10);
  configure();

//		  // Set discharge timeout (1min, all modules)
//		  send_command_broadcast_without_response(REG_CBCONFIG, (uint8_t[]){(2 << 4) | (1 << 3)}, 1);
//		  // Disable discharge (all modules)
//		  send_command_broadcast_without_response(REG_CBENBL, (uint8_t[]){0, 0}, 2);
//		  // Set communication timeout (10s) (all modules)
//		  send_command_broadcast_without_response(REG_CTO, (uint8_t[]){(6 << 4)}, 1);
//		  while (1);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    HAL_GPIO_TogglePin(LED_G_GPIO_Port,LED_G_Pin);
    // Set discharge timeout (1min, all modules)
    send_command_broadcast_without_response(REG_CBCONFIG, (uint8_t[]){(2 << 4) | (1 << 3)}, 1);
    // Disable discharge (all modules)
    send_command_broadcast_without_response(REG_CBENBL, (uint8_t[]){0, 0}, 2);
    // Set communication timeout (10s) (all modules)
    send_command_broadcast_without_response(REG_CTO, (uint8_t[]){(6 << 4)}, 1);

    // Trigger all devices to sample
    send_command_broadcast_without_response(REG_CMD, (uint8_t[]){SYNC_SAMPLE, 0xFF, 0xFF, 0xFF, 0x00, 0x04}, 6);
    HAL_Delay(10);

    pack_voltage = 0;
    max_voltage = 0;
    min_voltage = 65535;

    // Read and process data from each module
    for(int module=1; module<7; module++) {
  	  send_command_directed_with_response(module, REG_CMD, (uint8_t[]){READ_SAMPLED_VALUES}, 1);

  	  uint8_t rx_data_buffer[64];
  	  int received = HAL_UART_Receive(&huart2, rx_data_buffer, 51, 1000);
        uint16_t rx_crc = crc16(rx_data_buffer, 51);
        if (received == 0 && rx_crc == 0) {
          printf("Module %u:", module);
          for (int cell = 0; cell < 16; cell++) {
            // nb. Cells are in reverse, cell 16 is reported first
            cell_voltage[module][cell] = rx_data_buffer[(15 - cell) * 2 + 1] << 8 | rx_data_buffer[(15 - cell) * 2 + 2];
            pack_voltage += cell_voltage[module][cell];
            if (cell_voltage[module][cell] > max_voltage) max_voltage = cell_voltage[module][cell];
            if (cell_voltage[module][cell] < min_voltage) min_voltage = cell_voltage[module][cell];
            printf(" %f", (float)cell_voltage[module][cell] / 13107.f);
          }
          printf("\n");
        } else {
          printf("RX Error\n");
          goto softreset;
        }
    }
    //printf("Pack: %f\n",(float)pack_voltage /  13107.f);
    printf("Max: %f Min: %f\n",(float)max_voltage /  13107.f, (float)min_voltage /  13107.f);

    // Work out if balancing is required
    if (max_voltage > BALANCE_MIN) {
      if (max_voltage > min_voltage + BALANCE_DIFF) {  // Min cell + 10mV
        // At least one cell is overcharged, lets balance!
        balance_threshold = min_voltage + BALANCE_DIFF;                        // Min cell + 10mV
        if (balance_threshold < BALANCE_MIN) balance_threshold = BALANCE_MIN;  // No less than BALANCE_MIN
      } else {
        // Cells are balanced
        balance_threshold = 0;
      }
    } else {
      // Under balancing threshold
      balance_threshold = 0;
    }

    if(balance_threshold)
    	printf("Balancing to: %f\n",(float)balance_threshold /  13107.f);
    else
    	printf("Not balancing\n");

    // Balancing
    for (int module = 1; module < 7; module++) {
      balance_bitmap[module] = 0;
      // Only balance if conditions are appropriate
      if (balance_threshold) {
        // Add up to MAX_BALANCE_CELLS to balancing bitmap
        for (int n = 0; n < MAX_BALANCE_CELLS; n++) {
          uint16_t max_v = 0;
          int8_t selected_cell = 0;
          // Loop over each cell
          for (int cell = 0; cell < 16; cell++) {
            // Ignore cell if already balancing
            if (balance_bitmap[module] & (1 << cell)) continue;
            // If cell is highest cell so far, provisionally select it
            if (cell_voltage[module][cell] > balance_threshold) {
              if (cell_voltage[module][cell] > max_v) {
                selected_cell = cell + 1;
                max_v = cell_voltage[module][cell];
              }
            }
          }
          // Add selected candidate to final bitmap
          if (selected_cell) balance_bitmap[module] |= (1 << (selected_cell - 1));
        }
        //printf("Module %u: %X\n", module, balance_bitmap[module]);
        send_command_directed_without_response(module, REG_CBENBL, (uint8_t[]){balance_bitmap[module] >> 8, balance_bitmap[module]}, 2);
      }
    }

    printf("\n");
    HAL_Delay(2000);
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSE;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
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
  hfdcan1.Init.AutoRetransmission = DISABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 16;
  hfdcan1.Init.NominalSyncJumpWidth = 1;
  hfdcan1.Init.NominalTimeSeg1 = 1;
  hfdcan1.Init.NominalTimeSeg2 = 1;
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
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_SWAP_INIT;
  huart1.AdvancedInit.Swap = UART_ADVFEATURE_SWAP_ENABLE;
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
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 250000;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  HAL_GPIO_WritePin(GPIOA, BQ_PWR_EN_Pin|BQ_WAKE_Pin|CAN_SLEEP_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LED_G_Pin|LED_Y_Pin|LED_R_Pin|OUT3_Pin
                          |OUT2_Pin|OUT1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : BQ_PWR_EN_Pin BQ_WAKE_Pin CAN_SLEEP_Pin */
  GPIO_InitStruct.Pin = BQ_PWR_EN_Pin|BQ_WAKE_Pin|CAN_SLEEP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : BQ_FAULT_N_Pin IN2_Pin IN1_Pin */
  GPIO_InitStruct.Pin = BQ_FAULT_N_Pin|IN2_Pin|IN1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : LED_G_Pin LED_Y_Pin LED_R_Pin OUT3_Pin
                           OUT2_Pin OUT1_Pin */
  GPIO_InitStruct.Pin = LED_G_Pin|LED_Y_Pin|LED_R_Pin|OUT3_Pin
                          |OUT2_Pin|OUT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : IN4_Pin IN3_Pin */
  GPIO_InitStruct.Pin = IN4_Pin|IN3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
PUTCHAR_PROTOTYPE
{
  /* Place your implementation of fputc here */
  /* e.g. write a character to the USART1 and Loop until the end of transmission */
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xFFFF);

  return ch;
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
