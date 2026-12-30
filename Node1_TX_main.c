/*
 * NODE 1 - SENSOR TRANSMITTER  (FIXED VERSION)
 * MCU: STM32F446RE
 *
 * AHT10 : I2C1 - PB6 SCL, PB7 SDA, address 0x38
 * MQ-6  : Analog output AO - PC1 / ADC1_IN11
 * CAN1  : PB8 RX, PB9 TX
 * CAN   : 500 kbps, Standard ID 0x100, DLC 8
 *
 * CAN payload (unchanged, matches Node 2):
 * [0..1] Temperature x10, signed int16, big-endian
 * [2..3] Humidity x10, unsigned int16, big-endian
 * [4]    Gas status: 0 normal, 1 detected
 * [5]    Validity flags: bit0 AHT10 valid, bit1 MQ6 sampled
 * [6..7] Sequence number, big-endian
 *
 * WHAT WAS FIXED (AHT10 not working together with CAN):
 * 1) This file now enables the I2C1 / CAN1 / GPIOB clocks itself and sets
 *    the pins itself (PB6/PB7 = I2C1 AF4 open-drain, PB8/PB9 = CAN1 AF9).
 *    It no longer depends on the CubeMX msp file having I2C1 enabled.
 *    (It still works if the msp file exists - our pin setup runs last.)
 * 2) I2C bus recovery: 9 clock pulses + STOP before I2C starts, so a sensor
 *    that is holding SDA low after a reset is released.
 * 3) 300 ms power-up wait before the first AHT10 command.
 * 4) The sensor is READ every cycle exactly like the standalone program
 *    (the old code skipped the read when AHT10_Init() had failed). After a
 *    failed read the whole I2C1 peripheral is reset, the sensor is
 *    re-initialised and a read is tried again in the same cycle.
 * 5) Debug variables aht_fail_stage and aht_i2c_error (see below).
 *
 * If you still keep the CubeMX msp file: that is fine. Do not delete it.
 */

#include "main.h"
#include <stdint.h>
#include <stddef.h>

/* Peripheral handles */
CAN_HandleTypeDef hcan1;
I2C_HandleTypeDef hi2c1;
ADC_HandleTypeDef hadc1;

/* User configuration */
#define AHT10_ADDRESS       (0x38U << 1)   /* HAL 8-bit address */
#define CAN_MESSAGE_ID      0x100U
#define MQ6_GAS_THRESHOLD   2500U         /* Calibrate using your ADC readings */
#define AHT10_RETRY_COUNT   5U

/* Pin definitions */
#define I2C1_PORT           GPIOB
#define I2C1_SCL_PIN        GPIO_PIN_6
#define I2C1_SDA_PIN        GPIO_PIN_7
#define CAN1_PORT           GPIOB
#define CAN1_RX_PIN         GPIO_PIN_8
#define CAN1_TX_PIN         GPIO_PIN_9

/* Sensor data */
static float temperature = 0.0f;
static float humidity = 0.0f;
static uint8_t gas_detected = 0U;
static uint8_t sensor_valid = 0U;
static uint16_t sequence_number = 0U;

/*
 * DEBUG VARIABLES - add them to "Live Expressions" in STM32CubeIDE.
 * aht_fail_stage tells you WHERE the AHT10 failed:
 *   0 = no error (last read was OK)
 *   1 = sensor does not answer its address (wiring / power / pull-ups / pins)
 *   2 = init command not accepted
 *   3 = measure command not accepted
 *   4 = could not read the 6 data bytes
 *   5 = sensor stayed busy
 *   6 = value out of range
 *   7 = I2C1 peripheral setup failed
 * aht_i2c_error = HAL_I2C_GetError() code of the last failure
 *   (bit0 BERR, bit1 ARLO, bit2 AF = no ACK, bit3 OVR, bit5 TIMEOUT)
 */
volatile uint8_t  aht_fail_stage = 0U;
volatile uint32_t aht_i2c_error = 0U;
volatile uint32_t aht_recover_count = 0U;

/* Function prototypes */
void SystemClock_Config(void);
void Error_Handler(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_ADC1_Init(void);
static void Pins_Config(void);
static void I2C1_BusRecovery(void);
static HAL_StatusTypeDef I2C1_Setup(void);

static HAL_StatusTypeDef AHT10_Init(void);
static HAL_StatusTypeDef AHT10_Read(float *temp, float *hum);
static HAL_StatusTypeDef MQ6_Read(uint16_t *adc_value, uint8_t *gas_status);
static void CAN_Filter_Config(void);
static HAL_StatusTypeDef CAN_Transmit_Data(float temp, float hum,
                                            uint8_t gas, uint8_t valid,
                                            uint16_t sequence);

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_CAN1_Init();

    /* I2C1 is set up here with bus recovery and its own pin setup. */
    if (I2C1_Setup() != HAL_OK)
    {
        Error_Handler();
    }

    MX_ADC1_Init();

    /* AHT10 needs time after power-up. Wait, then send the init command.
     * The result is ignored on purpose: the standalone working program
     * also reads the sensor even if this first init did not succeed. */
    HAL_Delay(300U);
    (void)AHT10_Init();

    CAN_Filter_Config();

    if (HAL_CAN_Start(&hcan1) != HAL_OK)
    {
        Error_Handler();
    }

    while (1)
    {
        uint16_t mq6_adc_value = 0U;
        uint8_t aht_ok = 0U;
        sensor_valid = 0U;

        /* STEP 1: Read AHT10 exactly like the standalone program: just try.
         * (Old code only read after AHT10_Init() succeeded - that was a
         * difference from the working program.) */
        if (AHT10_Read(&temperature, &humidity) == HAL_OK)
        {
            aht_ok = 1U;
        }
        else
        {
            /* Recovery: reset I2C1 completely, re-initialise the sensor,
             * then try to read once more in the same cycle. */
            aht_recover_count++;

            if (I2C1_Setup() == HAL_OK)
            {
                (void)AHT10_Init();
                HAL_Delay(50U);

                if (AHT10_Read(&temperature, &humidity) == HAL_OK)
                {
                    aht_ok = 1U;
                }
            }
            else
            {
                aht_fail_stage = 7U;
            }
        }

        if (aht_ok != 0U)
        {
            sensor_valid |= (1U << 0);
            aht_fail_stage = 0U;
            aht_i2c_error = 0U;
        }

        /* STEP 2: Read MQ-6 analog output on PC1 / ADC1_IN11. */
        if (MQ6_Read(&mq6_adc_value, &gas_detected) == HAL_OK)
        {
            sensor_valid |= (1U << 1);
        }
        else
        {
            gas_detected = 0U;
        }

        /* STEP 3: Transmit both sensor values and validity flags over CAN. */
        if (CAN_Transmit_Data(temperature, humidity, gas_detected,
                              sensor_valid, sequence_number) == HAL_OK)
        {
            sequence_number++;
        }

        HAL_Delay(2000U);
    }
}

/* ------------------------------------------------------------------ */
/* PIN SETUP for I2C1 and CAN1 (done in this file, runs after any MSP) */
/* ------------------------------------------------------------------ */
static void Pins_Config(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* I2C1: PB6 = SCL, PB7 = SDA -> AF4, open-drain, pull-up */
    gpio.Pin = I2C1_SCL_PIN | I2C1_SDA_PIN;
    gpio.Mode = GPIO_MODE_AF_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(I2C1_PORT, &gpio);

    /* CAN1: PB8 = RX, PB9 = TX -> AF9, push-pull */
    gpio.Pin = CAN1_RX_PIN | CAN1_TX_PIN;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(CAN1_PORT, &gpio);
}

/* ------------------------------------------------------------------ */
/* I2C BUS RECOVERY: frees a sensor that holds SDA low                 */
/* ------------------------------------------------------------------ */
static void I2C1_BusRecovery(void)
{
    GPIO_InitTypeDef gpio = {0};
    uint8_t pulse;

    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Use SCL and SDA as normal open-drain outputs, both released (high). */
    gpio.Pin = I2C1_SCL_PIN | I2C1_SDA_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(I2C1_PORT, &gpio);

    HAL_GPIO_WritePin(I2C1_PORT, I2C1_SCL_PIN | I2C1_SDA_PIN, GPIO_PIN_SET);
    HAL_Delay(1U);

    /* If SDA is stuck low, clock SCL up to 9 times until the sensor lets go. */
    for (pulse = 0U; pulse < 9U; pulse++)
    {
        if (HAL_GPIO_ReadPin(I2C1_PORT, I2C1_SDA_PIN) == GPIO_PIN_SET)
        {
            break;
        }
        HAL_GPIO_WritePin(I2C1_PORT, I2C1_SCL_PIN, GPIO_PIN_RESET);
        HAL_Delay(1U);
        HAL_GPIO_WritePin(I2C1_PORT, I2C1_SCL_PIN, GPIO_PIN_SET);
        HAL_Delay(1U);
    }

    /* Generate a STOP condition: SDA goes low -> high while SCL is high. */
    HAL_GPIO_WritePin(I2C1_PORT, I2C1_SDA_PIN, GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(I2C1_PORT, I2C1_SDA_PIN, GPIO_PIN_SET);
    HAL_Delay(1U);
}

/* ------------------------------------------------------------------ */
/* I2C1 FULL SETUP (used at start-up AND for recovery after an error)  */
/* I2C1 INITIALIZATION: 100 kHz, 7-bit addressing.                     */
/* ------------------------------------------------------------------ */
static HAL_StatusTypeDef I2C1_Setup(void)
{
    HAL_StatusTypeDef status;

    hi2c1.Instance = I2C1;

    /* Clock must be ON before touching I2C1 registers. */
    __HAL_RCC_I2C1_CLK_ENABLE();
    (void)HAL_I2C_DeInit(&hi2c1);

    /* DeInit may switch the clock off (if an MSP exists), so enable again
     * and hard-reset the I2C1 block to clear any stuck BUSY flag. */
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();

    I2C1_BusRecovery();

    hi2c1.Init.ClockSpeed = 100000U;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0U;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0U;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

    status = HAL_I2C_Init(&hi2c1);

    /* Our own pin setup runs LAST so it always wins over any other setup. */
    Pins_Config();

    return status;
}

/* AHT10 INITIALIZATION: same commands as the independently working program. */
static HAL_StatusTypeDef AHT10_Init(void)
{
    uint8_t init_cmd[3] = {0xE1U, 0x08U, 0x00U};

    /* First confirm that the sensor acknowledges address 0x38. */
    if (HAL_I2C_IsDeviceReady(&hi2c1, AHT10_ADDRESS, 3U, 300U) != HAL_OK)
    {
        aht_fail_stage = 1U;
        aht_i2c_error = HAL_I2C_GetError(&hi2c1);
        return HAL_ERROR;
    }

    if (HAL_I2C_Master_Transmit(&hi2c1, AHT10_ADDRESS,
                                init_cmd, sizeof(init_cmd), 300U) != HAL_OK)
    {
        aht_fail_stage = 2U;
        aht_i2c_error = HAL_I2C_GetError(&hi2c1);
        return HAL_ERROR;
    }

    HAL_Delay(20U);   /* sensor needs about 10 ms to calibrate */
    return HAL_OK;
}

/* AHT10 TEMPERATURE AND HUMIDITY READING. */
static HAL_StatusTypeDef AHT10_Read(float *temp, float *hum)
{
    uint8_t measure_cmd[3] = {0xACU, 0x33U, 0x00U};
    uint8_t data[6] = {0U};
    HAL_StatusTypeDef status = HAL_ERROR;
    uint8_t ready = 0U;
    uint32_t raw_humidity;
    uint32_t raw_temperature;
    float new_temp;
    float new_hum;

    if ((temp == NULL) || (hum == NULL))
    {
        return HAL_ERROR;
    }

    /* Trigger a new measurement. */
    status = HAL_I2C_Master_Transmit(&hi2c1, AHT10_ADDRESS,
                                     measure_cmd, sizeof(measure_cmd), 500U);
    if (status != HAL_OK)
    {
        aht_fail_stage = 3U;
        aht_i2c_error = HAL_I2C_GetError(&hi2c1);
        return status;
    }

    /* Allow the AHT10 conversion time. */
    HAL_Delay(80U);

    /* Read status/data. Retry if the sensor still reports busy. */
    for (uint8_t retry = 0U; retry < AHT10_RETRY_COUNT; retry++)
    {
        status = HAL_I2C_Master_Receive(&hi2c1, AHT10_ADDRESS,
                                        data, sizeof(data), 500U);
        if (status == HAL_OK)
        {
            if ((data[0] & 0x80U) == 0U)
            {
                ready = 1U;
                break;
            }
        }
        HAL_Delay(10U);
    }

    if (status != HAL_OK)
    {
        aht_fail_stage = 4U;
        aht_i2c_error = HAL_I2C_GetError(&hi2c1);
        return HAL_ERROR;
    }

    if (ready == 0U)
    {
        aht_fail_stage = 5U;
        return HAL_ERROR;
    }

    /* Extract 20-bit humidity value. */
    raw_humidity = ((uint32_t)data[1] << 12) |
                   ((uint32_t)data[2] << 4)  |
                   ((uint32_t)data[3] >> 4);

    /* Extract 20-bit temperature value. */
    raw_temperature = (((uint32_t)data[3] & 0x0FU) << 16) |
                      ((uint32_t)data[4] << 8) |
                      (uint32_t)data[5];

    /* Convert raw values to %RH and degrees Celsius. */
    new_hum = ((float)raw_humidity * 100.0f) / 1048576.0f;
    new_temp = (((float)raw_temperature * 200.0f) / 1048576.0f) - 50.0f;

    /* Reject impossible values rather than transmitting bad sensor data.
     * The caller's variables are only changed when the values are good. */
    if ((new_hum > 100.0f) || (new_temp < -40.0f) || (new_temp > 85.0f))
    {
        aht_fail_stage = 6U;
        return HAL_ERROR;
    }

    *hum = new_hum;
    *temp = new_temp;
    return HAL_OK;
}

/* MQ-6 ANALOG OUTPUT READING. */
static HAL_StatusTypeDef MQ6_Read(uint16_t *adc_value, uint8_t *gas_status)
{
    HAL_StatusTypeDef status;

    if ((adc_value == NULL) || (gas_status == NULL))
    {
        return HAL_ERROR;
    }

    status = HAL_ADC_Start(&hadc1);
    if (status != HAL_OK)
    {
        return status;
    }

    status = HAL_ADC_PollForConversion(&hadc1, 100U);
    if (status == HAL_OK)
    {
        *adc_value = (uint16_t)HAL_ADC_GetValue(&hadc1);
        *gas_status = (*adc_value >= MQ6_GAS_THRESHOLD) ? 1U : 0U;
    }

    (void)HAL_ADC_Stop(&hadc1);
    return status;
}

/* CAN ACCEPT-ALL FILTER. */
static void CAN_Filter_Config(void)
{
    CAN_FilterTypeDef filter = {0};

    filter.FilterBank = 0U;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = 0x0000U;
    filter.FilterIdLow = 0x0000U;
    filter.FilterMaskIdHigh = 0x0000U;
    filter.FilterMaskIdLow = 0x0000U;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14U;

    if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK)
    {
        Error_Handler();
    }
}

/* CAN DATA TRANSMISSION: payload matches the Node 2 receiver. */
static HAL_StatusTypeDef CAN_Transmit_Data(float temp, float hum,
                                            uint8_t gas, uint8_t valid,
                                            uint16_t sequence)
{
    CAN_TxHeaderTypeDef tx_header = {0};
    uint32_t tx_mailbox;
    uint8_t tx_data[8] = {0U};
    int16_t temp_x10 = 0;
    uint16_t hum_x10 = 0U;
    uint32_t start_time;
    uint16_t temp_bits;

    if ((valid & (1U << 0)) != 0U)
    {
        /* Round to one decimal place without requiring lroundf/libm. */
        float scaled_temp = temp * 10.0f;
        float scaled_hum = hum * 10.0f;
        temp_x10 = (int16_t)((scaled_temp >= 0.0f) ?
                             (scaled_temp + 0.5f) : (scaled_temp - 0.5f));
        hum_x10 = (uint16_t)(scaled_hum + 0.5f);
    }

    /* Temperature: signed 16-bit, big-endian. */
    temp_bits = (uint16_t)temp_x10;
    tx_data[0] = (uint8_t)(temp_bits >> 8);
    tx_data[1] = (uint8_t)(temp_bits & 0xFFU);

    /* Humidity: unsigned 16-bit, big-endian. */
    tx_data[2] = (uint8_t)(hum_x10 >> 8);
    tx_data[3] = (uint8_t)(hum_x10 & 0xFFU);

    tx_data[4] = gas;
    tx_data[5] = valid;
    tx_data[6] = (uint8_t)(sequence >> 8);
    tx_data[7] = (uint8_t)(sequence & 0xFFU);

    tx_header.StdId = CAN_MESSAGE_ID;
    tx_header.ExtId = 0U;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 8U;
    tx_header.TransmitGlobalTime = DISABLE;

    /* Wait briefly for a free CAN mailbox. */
    start_time = HAL_GetTick();
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U)
    {
        if ((HAL_GetTick() - start_time) > 100U)
        {
            return HAL_TIMEOUT;
        }
    }

    return HAL_CAN_AddTxMessage(&hcan1, &tx_header, tx_data, &tx_mailbox);
}

/* SYSTEM CLOCK: 180 MHz SYSCLK, APB1 = 45 MHz, APB2 = 90 MHz. */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    osc.PLL.PLLM = 8U;
    osc.PLL.PLLN = 180U;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = 2U;
    osc.PLL.PLLR = 2U;

    if (HAL_RCC_OscConfig(&osc) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_PWREx_EnableOverDrive() != HAL_OK)
    {
        Error_Handler();
    }

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV4;
    clk.APB2CLKDivider = RCC_HCLK_DIV2;

    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK)
    {
        Error_Handler();
    }
}

/* CAN1 INITIALIZATION: 45 MHz / (5 * (1 + 13 + 4)) = 500 kbit/s. */
static void MX_CAN1_Init(void)
{
    /* Clock must be ON before CAN1 registers are written. */
    __HAL_RCC_CAN1_CLK_ENABLE();

    hcan1.Instance = CAN1;
    hcan1.Init.Prescaler = 5U;
    hcan1.Init.Mode = CAN_MODE_NORMAL;
    hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
    hcan1.Init.TimeSeg1 = CAN_BS1_13TQ;
    hcan1.Init.TimeSeg2 = CAN_BS2_4TQ;
    hcan1.Init.TimeTriggeredMode = DISABLE;
    hcan1.Init.AutoBusOff = DISABLE;
    hcan1.Init.AutoWakeUp = DISABLE;
    hcan1.Init.AutoRetransmission = ENABLE;
    hcan1.Init.ReceiveFifoLocked = DISABLE;
    hcan1.Init.TransmitFifoPriority = DISABLE;

    if (HAL_CAN_Init(&hcan1) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ADC1 INITIALIZATION: PC1 = ADC1_IN11. */
static void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef config = {0};

    __HAL_RCC_ADC1_CLK_ENABLE();

    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1U;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;

    if (HAL_ADC_Init(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }

    config.Channel = ADC_CHANNEL_11;
    config.Rank = 1U;
    config.SamplingTime = ADC_SAMPLETIME_480CYCLES;

    if (HAL_ADC_ConfigChannel(&hadc1, &config) != HAL_OK)
    {
        Error_Handler();
    }
}

/* GPIO: clocks + PC1 analog input. I2C/CAN pins are set in Pins_Config(). */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_1;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &gpio);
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
    (void)file;
    (void)line;
}
#endif
