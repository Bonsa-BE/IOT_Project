/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : NB-IoT (BC66) MQTT connect + SD logging (ported from Arduino)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "fatfs.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdarg.h>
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
I2C_HandleTypeDef hi2c3;

SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */

/* ---- Modem UART: USART6 (PC6 TX / PC7 RX), 115200 baud ----
 * USART2 (PA2/PA3, ST-LINK VCP) is used for debug output.
 * For the PCB, swap to (&huart2) and move the debug output elsewhere.
 */
#define MODEM_UART          (&huart2) //(&huart2) for PCB
#define DEBUG_UART          (&huart6)

/* ---- FatFs objects: names depend on how the driver was generated ----
 * CubeMX SD/SPI driver     : SDFatFS  / SDPath
 * User-defined driver      : USERFatFS / USERPath
 */
#define FS_OBJ              USERFatFS
#define FS_PATH             USERPath

/* ---- MQTT configuration ---- */
static const char     MQTT_BROKER[]    = "broker.hivemq.com";
static const uint16_t MQTT_PORT        = 1883;
static const char     MQTT_CLIENT_ID[] = "STM32";
static const char     MQTT_TOPIC[]     = "schetenmeters";

/* ---- State flags ---- */
static bool sdReady               = false;
static bool mqttOpenPending       = false;
static bool mqttConnectPending    = false;
static bool mqttConnected         = false;
static volatile bool netRegistered = false;   /* set when +CEREG reports 1 or 5 */

/* ---- Modem RX: interrupt driven, ring buffer ---- */
#define RX_BUF_SIZE         512U
static volatile uint8_t  rxBuf[RX_BUF_SIZE];
static volatile uint16_t rxHead = 0;
static volatile uint16_t rxTail = 0;
static uint8_t           rxByte;

/* ---- Modem response line buffer ---- */
#define MODEM_LINE_SIZE     160U
static char   modemLine[MODEM_LINE_SIZE];
static size_t modemLineLength = 0;

/* ---- Heartbeat ---- */
#define HEARTBEAT_INTERVAL  500U
static uint32_t lastHeartbeat  = 0;
static bool     heartbeatState = false;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_I2C3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ---------------------------------------------------------------- */
/* Debug output on USART2 (ST-LINK virtual COM port, 115200)       */
/* ---------------------------------------------------------------- */
static void dbg(const char *fmt, ...)
{
  char buf[128];
  va_list ap;

  va_start(ap, fmt);
  int len = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  if (len > 0)
  {
    if (len > (int)sizeof(buf) - 1)
      len = (int)sizeof(buf) - 1;
    HAL_UART_Transmit(DEBUG_UART, (uint8_t *)buf, (uint16_t)len, 100);
  }
}

/* ---------------------------------------------------------------- */
/* Heartbeat LED                                                    */
/* ---------------------------------------------------------------- */
static void updateHeartbeat(void)
{
  uint32_t now = HAL_GetTick();

  if ((now - lastHeartbeat) >= HEARTBEAT_INTERVAL)
  {
    lastHeartbeat  = now;
    heartbeatState = !heartbeatState;

    HAL_GPIO_WritePin(GPIOB, LED1_Pin,
                      heartbeatState ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
}

/* ---------------------------------------------------------------- */
/* Modem TX                                                         */
/* ---------------------------------------------------------------- */
static void modemSend(const char *s)
{
  HAL_StatusTypeDef status;

  dbg("\r\n>>> MODEM TX: %s", s);   /* s already ends with \r\n */

  status = HAL_UART_Transmit(MODEM_UART, (uint8_t *)s,
                             (uint16_t)strlen(s), 1000);

  if (status != HAL_OK)
    dbg("MODEM TX ERROR %d\r\n", status);
}

/* ---------------------------------------------------------------- */
/* MQTT: connect (handshake)                                        */
/* ---------------------------------------------------------------- */
static void connectMQTT(void)
{
  char cmd[80];

  mqttConnectPending = true;

  snprintf(cmd, sizeof(cmd), "AT+QMTCONN=0,\"%s\"\r\n", MQTT_CLIENT_ID);
  modemSend(cmd);
}

/* ---------------------------------------------------------------- */
/* Process one modem response line                                  */
/* ---------------------------------------------------------------- */
static void processModemLine(void)
{
  if (modemLineLength == 0U)
    return;

  modemLine[modemLineLength] = '\0';

  dbg("MODEM RX: [%s]\r\n", modemLine);

  /* Network registration: +CEREG: <n>,<stat>  or URC  +CEREG: <stat> */
  const char *p = strstr(modemLine, "+CEREG:");
  if (p != NULL)
  {
    int a = -1, b = -1;
    int n = sscanf(p, "+CEREG: %d,%d", &a, &b);
    int stat = (n >= 2) ? b : ((n == 1) ? a : -1);

    if (stat == 1 || stat == 5)      /* 1 = home, 5 = roaming */
      netRegistered = true;
  }

  /* MQTT TCP transport opened */
  if (strstr(modemLine, "+QMTOPEN: 0,0") != NULL)
  {
    mqttOpenPending = false;
    dbg("MQTT transport opened\r\n");
    connectMQTT();
  }
  /* MQTT transport open failure */
  else if (strstr(modemLine, "+QMTOPEN: 0,") != NULL)
  {
    mqttOpenPending = false;
    mqttConnected   = false;
    dbg("MQTT transport open failed\r\n");
  }

  /* MQTT connection successful */
  if (strstr(modemLine, "+QMTCONN: 0,0,0") != NULL)
  {
    mqttConnectPending = false;
    mqttConnected      = true;
    HAL_GPIO_WritePin(GPIOB, LED0_Pin, GPIO_PIN_SET);
    dbg("MQTT connection successful\r\n");
  }
  /* MQTT connection rejected */
  else if (strstr(modemLine, "+QMTCONN: 0,") != NULL)
  {
    mqttConnectPending = false;
    mqttConnected      = false;
    HAL_GPIO_WritePin(GPIOB, LED0_Pin, GPIO_PIN_RESET);
    dbg("MQTT connection failed\r\n");
  }

  /* Generic AT error */
  if (strstr(modemLine, "ERROR") != NULL)
  {
    if (mqttOpenPending)
    {
      mqttOpenPending = false;
      dbg("QMTOPEN command error\r\n");
    }

    if (mqttConnectPending)
    {
      mqttConnectPending = false;
      dbg("QMTCONN command error\r\n");
    }
  }

  modemLineLength = 0U;
}

/* ---------------------------------------------------------------- */
/* Drain the RX ring buffer and parse complete lines                */
/* ---------------------------------------------------------------- */
static void modemPump(void)
{
  while (rxTail != rxHead)
  {
    char c = (char)rxBuf[rxTail];
    rxTail = (uint16_t)((rxTail + 1U) % RX_BUF_SIZE);

    if (c == '\r' || c == '\n')
    {
      processModemLine();
    }
    else if (modemLineLength < (MODEM_LINE_SIZE - 1U))
    {
      modemLine[modemLineLength++] = c;
    }
    else
    {
      /* Line too long: reset */
      modemLineLength = 0U;
    }
  }
}

/* Wait while still reading the modem (use instead of HAL_Delay) */
static void modemWait(uint32_t ms)
{
  uint32_t t = HAL_GetTick();

  while ((HAL_GetTick() - t) < ms)
  {
    updateHeartbeat();
    modemPump();
  }
}

/* ---------------------------------------------------------------- */
/* Wait until the modem is registered on the network (CEREG 1 or 5) */
/* ---------------------------------------------------------------- */
static bool waitForNetwork(uint32_t timeoutMs)
{
  uint32_t t0 = HAL_GetTick();

  dbg("\r\n========== WAITING FOR NETWORK ==========\r\n");

  while ((HAL_GetTick() - t0) < timeoutMs)
  {
    netRegistered = false;
    modemSend("AT+CEREG?\r\n");
    modemWait(2000);

    if (netRegistered)
    {
      dbg("Network registered\r\n");
      return true;
    }
  }

  dbg("Network registration TIMEOUT\r\n");
  return false;
}

/* ---------------------------------------------------------------- */
/* MQTT: open TCP connection to broker                              */
/* ---------------------------------------------------------------- */
static void openMQTT(void)
{
  char cmd[100];

  typedef struct { const char *cmd; uint32_t waitMs; } diag_t;


  mqttOpenPending    = false;
  mqttConnectPending = false;
  mqttConnected      = false;

  /* 1. Wait for the network (up to 60 s) */
  //modemSend("AT+QRST=1\r\n");    modemWait(1500);     /* reset module, only do when severe lockup*/
  modemSend("AT+QMTOPEN?\r\n");    modemWait(1500);   /* shows any open client */
  modemSend("AT+QMTDISC=0\r\n");   modemWait(2000);   /* disconnect MQTT, ERROR if none */
  modemSend("AT+QMTCLOSE=0\r\n");  modemWait(2000);   /* close the network socket */
  waitForNetwork(60000);
  dbg("\r\n========== CHECK/SET DNS ==========\r\n");
  modemSend("AT+QIDNSCFG=1\r\n");                          modemWait(1500);   /* current */
  modemSend("AT+QIDNSCFG=1,\"8.8.8.8\",\"8.8.4.4\"\r\n");  modemWait(1500);   /* set */
  modemSend("AT+QIDNSCFG=1\r\n");                          modemWait(1500);   /* verify */

  /* 2. Diagnostics, replies are now read and printed while waiting */
  dbg("\r\n========== NETWORK DIAGNOSTICS ==========\r\n");

  static const diag_t diagnostics[] =
    {
      { "AT+CPIN?\r\n",                       1500 },
      { "AT+CSQ\r\n",                         1500 },
      { "AT+CEREG?\r\n",                      1500 },
      { "AT+CGATT?\r\n",                      1500 },
      { "AT+CGDCONT?\r\n",                    1500 },
      { "AT+CGPADDR\r\n",                     1500 }
    };

    for (unsigned int i = 0; i < sizeof(diagnostics) / sizeof(diagnostics[0]); i++)
    {
      modemSend(diagnostics[i].cmd);
      modemWait(diagnostics[i].waitMs);
    }



  dbg("\r\n========== END DIAGNOSTICS ==========\r\n");

  /* 3. Open the MQTT network connection */
  dbg("\r\n========== OPENING MQTT ==========\r\n");

  mqttOpenPending = true;

  snprintf(cmd, sizeof(cmd), "AT+QMTOPEN=0,\"%s\",%u\r\n",
           MQTT_BROKER, (unsigned int)MQTT_PORT);

  modemSend(cmd);
}

/* ---------------------------------------------------------------- */
/* MQTT: publish                                                    */
/* ---------------------------------------------------------------- */
static void publishMQTT(const char *payload)
{
  char cmd[256];

  dbg("Publishing...\r\n");

  snprintf(cmd, sizeof(cmd),
           "AT+QMTPUB=0,0,0,0,\"%s\",\"%s\"\r\n",
           MQTT_TOPIC, payload);

  modemSend(cmd);
}

/* ---------------------------------------------------------------- */
/* UART RX callbacks (interrupt context): fill ring buffer          */
/* ---------------------------------------------------------------- */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == MODEM_UART->Instance)
  {
    uint16_t next = (uint16_t)((rxHead + 1U) % RX_BUF_SIZE);
    HAL_GPIO_TogglePin(GPIOB, LED2_Pin);
    if (next != rxTail)
    {
      rxBuf[rxHead] = rxByte;
      rxHead = next;
    }

    HAL_UART_Receive_IT(MODEM_UART, &rxByte, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == MODEM_UART->Instance)
  {
    /* Overrun / framing error: clear and keep receiving */
    __HAL_UART_CLEAR_OREFLAG(huart);
    HAL_UART_Receive_IT(MODEM_UART, &rxByte, 1);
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
  MX_USART2_UART_Init();
  MX_FATFS_Init();
  MX_SPI1_Init();
  MX_USART6_UART_Init();
  MX_USB_DEVICE_Init();
  MX_I2C3_Init();
  /* USER CODE BEGIN 2 */

  /* All LEDs off at startup */
  HAL_GPIO_WritePin(GPIOB,
                    LED0_Pin|LED1_Pin|LED2_Pin|LED3_Pin,
                    GPIO_PIN_RESET);

  dbg("\r\n=== Boot: BC66 MQTT test ===\r\n");

  /* MODEM UART TEST (polling, before interrupt reception starts) */
  uint8_t rxBuffer[64] = {0};
  uint32_t count = 0;
  HAL_StatusTypeDef status;

  dbg("\r\n--- MODEM POLLING TEST ---\r\n");

  modemSend("AT\r\n");

  HAL_Delay(100);

  while (count < sizeof(rxBuffer))
  {
    status = HAL_UART_Receive(MODEM_UART, &rxBuffer[count], 1, 300);

    if (status == HAL_OK)
      count++;
    else
      break;
  }

  dbg("Received %lu bytes\r\n", (unsigned long)count);

  if (count > 0)
  {
    dbg("MODEM RESPONSE:\r\n");
    HAL_UART_Transmit(DEBUG_UART, rxBuffer, (uint16_t)count, 1000);
    dbg("\r\n");
  }
  else
  {
    dbg("No modem response!\r\n");
    dbg("UART ERROR: 0x%lX\r\n", (unsigned long)MODEM_UART->ErrorCode);
  }

  /* Start interrupt reception after polling */
  if (HAL_UART_Receive_IT(MODEM_UART, &rxByte, 1) != HAL_OK)
  {
    dbg("ERROR starting UART interrupt reception\r\n");
  }

  HAL_Delay(2000);   /* modem power-up time */

  lastHeartbeat = HAL_GetTick();

  /* Start MQTT connection */
  openMQTT();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    static uint32_t lastPublish = 0;

    updateHeartbeat();

    if (mqttConnected &&
        (HAL_GetTick() - lastPublish) >= 30000U)
    {
      lastPublish = HAL_GetTick();
      publishMQTT("hello world");
    }

    /* Read modem responses from the ring buffer */
    modemPump();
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 72;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 3;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.ClockSpeed = 100000;
  hi2c3.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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
  /* USER CODE BEGIN USART2_Init 2 */
  HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);        /* USART2: USART2_IRQn */
  HAL_NVIC_EnableIRQ(USART2_IRQn);                /* USART2: USART2_IRQn */
   /* USER CODE END USART6_Init 2 */
  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */
  /* Clock + pins (only needed while USART6 is not enabled in the .ioc) */
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_USART6_CLK_ENABLE();                  /* USART2: __HAL_RCC_USART2_CLK_ENABLE(); */
  __HAL_RCC_GPIOC_CLK_ENABLE();                   /* USART2: __HAL_RCC_GPIOA_CLK_ENABLE(); */
  g.Pin       = GPIO_PIN_6 | GPIO_PIN_7;          /* USART2: GPIO_PIN_2 | GPIO_PIN_3 */
  g.Mode      = GPIO_MODE_AF_PP;
  g.Pull      = GPIO_PULLUP;
  g.Speed     = GPIO_SPEED_FREQ_LOW;
  g.Alternate = GPIO_AF8_USART6;                  /* USART2: GPIO_AF7_USART2 */
  HAL_GPIO_Init(GPIOC, &g);                       /* USART2: GPIOA */
  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */
  HAL_NVIC_SetPriority(USART6_IRQn, 1, 0);        /* USART2: USART2_IRQn */
  HAL_NVIC_EnableIRQ(USART6_IRQn);                /* USART2: USART2_IRQn */
  /* USER CODE END USART6_Init 2 */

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, Enable_CO2_Pin|Enable_HN3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, SPI1_CS_Pin|BTN3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LED3_Pin|LED2_Pin|LED1_Pin|LED0_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : Enable_CO2_Pin Enable_HN3_Pin */
  GPIO_InitStruct.Pin = Enable_CO2_Pin|Enable_HN3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : SPI1_CS_Pin BTN3_Pin */
  GPIO_InitStruct.Pin = SPI1_CS_Pin|BTN3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : LED3_Pin LED2_Pin LED1_Pin LED0_Pin */
  GPIO_InitStruct.Pin = LED3_Pin|LED2_Pin|LED1_Pin|LED0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : BTN1_Pin BTN2_Pin */
  GPIO_InitStruct.Pin = BTN1_Pin|BTN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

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
