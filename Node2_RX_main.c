/* GAS_RX (NODE 2) - STM32F446RE  [FIXED: temp/humidity now reach ThingSpeak]
 * CAN RX: ID 0x100, DLC 8
 * Data: [0..1] signed temperature x10 (big endian)
 * [2..3] humidity x10 (big endian)
 * [4] MQ6 status: 0 normal, 1 detected
 * [5] flags: bit0 AHT valid, bit1 MQ6 sampled
 * [6..7] reserved
 *
 * CubeMX pins:
 * CAN1 PB8=RX, PB9=TX
 * I2C2 PB10=SCL, PC12=SDA
 * USART3 PC10=TX, PC11=RX
 *
 * Keep generated stm32f4xx_hal_msp.c. Set Wi-Fi and ThingSpeak values below.
 */
#include "main.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>

#define WIFI_SSID "YOUR_WIFI_NAME"
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"
#define THINGSPEAK_WRITE_API_KEY "YOUR_WRITE_API_KEY"
#define CAN_RX_ID 0x100U
#define CAN_TIMEOUT_MS 5000U
#define UPLOAD_PERIOD_MS 20000U
#define WIFI_RETRY_MS 15000U
#define OLED_ADDR (0x3CU << 1)
#define OLED_W 128U
#define OLED_PAGES 8U

CAN_HandleTypeDef hcan1;
I2C_HandleTypeDef hi2c2;
UART_HandleTypeDef huart3;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_I2C2_Init(void);
static void MX_USART3_UART_Init(void);
void Error_Handler(void);

typedef struct {
 int16_t temp_x10;
 uint16_t hum_x10;
 uint8_t gas;
 uint8_t aht_valid;
 uint8_t gas_valid;
 uint8_t received;
 uint32_t last_rx;
} RxData;

static RxData rx = {0};
static uint8_t oled[OLED_W * OLED_PAGES];
static uint8_t oled_ok = 0U;
static uint8_t wifi_ok = 0U;

static void CAN_StartReceive(void);
static void CAN_Read(void);
static void OLED_Init(void);
static void OLED_Command(uint8_t cmd);
static void OLED_Clear(void);
static void OLED_Text(uint8_t x, uint8_t y, const char *s);
static void OLED_Update(void);
static const uint8_t *Glyph(char c);
static void ESP_Send(const char *s);
static uint8_t ESP_Wait(const char *match, uint32_t timeout);
static uint8_t ESP_Command(const char *cmd, const char *match, uint32_t timeout);
static uint8_t WiFi_Connect(void);
static uint8_t ThingSpeak_Send(void);

/* Small 5x7 font: uppercase letters, digits and basic punctuation. */
static const uint8_t digits[10][5] = {
 {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},
 {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
 {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},
 {0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
 {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E}
};
static const uint8_t letters[26][5] = {
 {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},
 {0x3E,0x41,0x41,0x41,0x22},{0x7F,0x41,0x41,0x22,0x1C},
 {0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
 {0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},
 {0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},
 {0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
 {0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},
 {0x3E,0x41,0x41,0x41,0x3E},{0x7F,0x09,0x09,0x09,0x06},
 {0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
 {0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},
 {0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},
 {0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
 {0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43}
};

static const uint8_t *Glyph(char c)
{
 static const uint8_t blank[5]={0,0,0,0,0};
 static const uint8_t colon[5]={0,0x36,0x36,0,0};
 static const uint8_t dot[5]={0,0x60,0x60,0,0};
 static const uint8_t dash[5]={0x08,0x08,0x08,0x08,0x08};
 static const uint8_t pct[5]={0x63,0x13,0x08,0x64,0x63};
 if(c>='a' && c<='z') c=(char)(c-'a'+'A');
 if(c>='0' && c<='9') return digits[c-'0'];
 if(c>='A' && c<='Z') return letters[c-'A'];
 if(c==':') return colon;
 if(c=='.') return dot;
 if(c=='-') return dash;
 if(c=='%') return pct;
 return blank;
}

static void OLED_Command(uint8_t cmd)
{
 uint8_t p[2]={0x00,cmd};
 (void)HAL_I2C_Master_Transmit(&hi2c2, OLED_ADDR, p, 2, 200);
}

static void OLED_Clear(void)
{
 memset(oled,0,sizeof(oled));
}

static void OLED_Text(uint8_t x, uint8_t y, const char *s)
{
 while(*s && x<122U) {
 const uint8_t *g=Glyph(*s++);
 for(uint8_t col=0;col<5U;col++) {
 for(uint8_t row=0;row<7U;row++) {
 uint16_t px=(uint16_t)x+col, py=(uint16_t)y+row;
 uint16_t index=(uint16_t)(px+(py/8U)*OLED_W);
 uint8_t mask=(uint8_t)(1U<<(py%8U));
 if(g[col]&(1U<<row)) oled[index]|=mask;
 else oled[index]&=(uint8_t)~mask;
 }
 }
 x=(uint8_t)(x+6U);
 }
}

static void OLED_Refresh(void)
{
 uint8_t packet[OLED_W+1U];
 packet[0]=0x40;
 for(uint8_t page=0;page<OLED_PAGES;page++) {
 OLED_Command((uint8_t)(0xB0U+page));
 OLED_Command(0x00);
 OLED_Command(0x10);
 memcpy(&packet[1],&oled[page*OLED_W],OLED_W);
 if(HAL_I2C_Master_Transmit(&hi2c2,OLED_ADDR,packet,sizeof(packet),500)!=HAL_OK)
 return;
 }
}

static void OLED_Init(void)
{
 const uint8_t init[]={0xAE,0xD5,0x80,0xA8,0x3F,0xD3,0x00,0x40,
 0x8D,0x14,0x20,0x02,0xA1,0xC8,0xDA,0x12,0x81,0x7F,
 0xD9,0xF1,0xDB,0x40,0xA4,0xA6,0xAF};
 HAL_Delay(100);
 if(HAL_I2C_IsDeviceReady(&hi2c2,OLED_ADDR,3,300)!=HAL_OK) {
 oled_ok=0U; return;
 }
 for(uint32_t i=0;i<sizeof(init);i++) OLED_Command(init[i]);
 oled_ok=1U;
 OLED_Clear();
 OLED_Refresh();
}

static void OLED_Update(void)
{
 char line[24];
 OLED_Clear();
 OLED_Text(0,0,"CAN MONITOR");
 /* On common dual-colour OLEDs, the top 16 pixel rows are yellow.
 Put Wi-Fi status at y=8 so it appears in that yellow band. */
 OLED_Text(0,8,wifi_ok ? "WIFI: CONNECTED" : "WIFI: NOT CONNECTED");
 if(!rx.received || (HAL_GetTick()-rx.last_rx)>CAN_TIMEOUT_MS) {
 OLED_Text(0,20,"WAITING CAN");
 OLED_Text(0,40,"CHECK NODE 1");
 } else {
 if(rx.aht_valid) {
 int16_t temp = rx.temp_x10;
 uint16_t hum = rx.hum_x10;

 /* Format temperature using integers.
 This avoids requiring floating-point printf support. */
 if(temp < 0) {
 (void)snprintf(line, sizeof(line), "TEMP: -%d.%d C",
 (int)(-temp / 10),
 (int)(-temp % 10));
 } else {
 (void)snprintf(line, sizeof(line), "TEMP: %d.%d C",
 (int)(temp / 10),
 (int)(temp % 10));
 }
 OLED_Text(0,16,line);

 /* Format humidity using integers. */
 (void)snprintf(line, sizeof(line), "HUM: %u.%u %%",
 (unsigned int)(hum / 10U),
 (unsigned int)(hum % 10U));
 OLED_Text(0,32,line);
 } else {
 OLED_Text(0,16,"AHT10 DATA ERR");
 }
 OLED_Text(0,48,rx.gas ? "GAS DETECTED":"GAS NORMAL");
 }
 OLED_Refresh();
}

static void CAN_StartReceive(void)
{
 CAN_FilterTypeDef f={0};
 f.FilterBank=0;
 f.FilterMode=CAN_FILTERMODE_IDMASK;
 f.FilterScale=CAN_FILTERSCALE_32BIT;
 f.FilterIdHigh=(uint16_t)(CAN_RX_ID<<5);
 f.FilterIdLow=0;
 f.FilterMaskIdHigh=(uint16_t)(0x7FFU<<5);
 f.FilterMaskIdLow=0;
 f.FilterFIFOAssignment=CAN_FILTER_FIFO0;
 f.FilterActivation=ENABLE;
 f.SlaveStartFilterBank=14;
 if(HAL_CAN_ConfigFilter(&hcan1,&f)!=HAL_OK) Error_Handler();
 if(HAL_CAN_Start(&hcan1)!=HAL_OK) Error_Handler();
}

static void CAN_Read(void)
{
 CAN_RxHeaderTypeDef h;
 uint8_t d[8];
 while(HAL_CAN_GetRxFifoFillLevel(&hcan1,CAN_RX_FIFO0)>0U) {
 if(HAL_CAN_GetRxMessage(&hcan1,CAN_RX_FIFO0,&h,d)!=HAL_OK) break;
 if(h.IDE==CAN_ID_STD && h.StdId==CAN_RX_ID &&
 h.RTR==CAN_RTR_DATA && h.DLC==8U) {
 uint16_t t=(uint16_t)(((uint16_t)d[0]<<8)|d[1]);
 rx.temp_x10=(int16_t)t;
 rx.hum_x10=(uint16_t)(((uint16_t)d[2]<<8)|d[3]);
 rx.gas=(d[4]!=0U)?1U:0U;
 rx.aht_valid=(d[5]&0x01U)?1U:0U;
 rx.gas_valid=(d[5]&0x02U)?1U:0U;
 rx.received=1U;
 rx.last_rx=HAL_GetTick();
 }
 }
}

static void ESP_Send(const char *s)
{
 (void)HAL_UART_Transmit(&huart3,(uint8_t *)s,(uint16_t)strlen(s),5000);
}

static uint8_t ESP_Wait(const char *match,uint32_t timeout)
{
 char buf[256]={0};
 uint16_t n=0;
 uint8_t ch;
 uint32_t start=HAL_GetTick();
 while((HAL_GetTick()-start)<timeout) {
 if(HAL_UART_Receive(&huart3,&ch,1,20)==HAL_OK) {
 if(n<sizeof(buf)-1U) buf[n++]=(char)ch;
 else { memmove(buf,buf+1,sizeof(buf)-2U); buf[sizeof(buf)-2U]=(char)ch; }
 buf[n]='\0';
 if(strstr(buf,match)!=NULL) return 1U;
 if(strstr(buf,"ERROR")!=NULL || strstr(buf,"FAIL")!=NULL) return 0U;
 }
 }
 return 0U;
}

static uint8_t ESP_Command(const char *cmd,const char *match,uint32_t timeout)
{
 /*
 * Match the proven standalone Wi-Fi program:
 * do not discard pending ESP8266 UART response bytes here.
 */
 ESP_Send(cmd);
 return ESP_Wait(match,timeout);
}

static uint8_t WiFi_Connect(void)
{
 char cmd[180];
 HAL_Delay(1500);
 if(!ESP_Command("AT\r\n","OK",3000)) return 0U;
 (void)ESP_Command("ATE0\r\n","OK",3000);
 if(!ESP_Command("AT+CWMODE=1\r\n","OK",3000)) return 0U;
 (void)ESP_Command("AT+CIPMUX=0\r\n","OK",3000);
 (void)snprintf(cmd,sizeof(cmd),"AT+CWJAP=\"%s\",\"%s\"\r\n",WIFI_SSID,WIFI_PASSWORD);
 return ESP_Command(cmd,"OK",25000);
}

static uint8_t ThingSpeak_Send(void)
{
 char req[350],cmd[50];
 char temp_str[12],hum_str[12];
 int len,t_abs;
 if(!rx.received || !rx.aht_valid ||
 (HAL_GetTick()-rx.last_rx)>CAN_TIMEOUT_MS) return 0U;

 if(!ESP_Command("AT+CIPSTART=\"TCP\",\"api.thingspeak.com\",80\r\n","OK",10000))
 return 0U;

 /*
  * FIX: do NOT use %f here. The default newlib-nano printf in STM32CubeIDE
  * has no float support, so %.1f prints NOTHING and ThingSpeak receives
  * "field1=&field2=&field3=0" -> only the gas field is stored.
  * The values are already integers (x10), so print them with %d.
  */
 t_abs = (rx.temp_x10 < 0) ? -(int)rx.temp_x10 : (int)rx.temp_x10;
 (void)snprintf(temp_str,sizeof(temp_str),"%s%d.%d",
 (rx.temp_x10 < 0) ? "-" : "", t_abs/10, t_abs%10);
 (void)snprintf(hum_str,sizeof(hum_str),"%u.%u",
 (unsigned int)(rx.hum_x10/10U),(unsigned int)(rx.hum_x10%10U));

 len=snprintf(req,sizeof(req),
 "GET /update?api_key=%s&field1=%s&field2=%s&field3=%u HTTP/1.1\r\n"
 "Host: api.thingspeak.com\r\nConnection: close\r\n\r\n",
 THINGSPEAK_WRITE_API_KEY,
 temp_str,hum_str,(unsigned int)rx.gas);

 if(len<=0 || len>=(int)sizeof(req)) {
 (void)ESP_Command("AT+CIPCLOSE\r\n","OK",2000); return 0U;
 }
 (void)snprintf(cmd,sizeof(cmd),"AT+CIPSEND=%d\r\n",len);
 ESP_Send(cmd);
 if(!ESP_Wait(">",5000)) {
 (void)ESP_Command("AT+CIPCLOSE\r\n","OK",2000); return 0U;
 }
 if(HAL_UART_Transmit(&huart3,(uint8_t *)req,(uint16_t)len,5000)!=HAL_OK) {
 (void)ESP_Command("AT+CIPCLOSE\r\n","OK",2000); return 0U;
 }
 if(!ESP_Wait("SEND OK",10000)) {
 (void)ESP_Command("AT+CIPCLOSE\r\n","OK",2000); return 0U;
 }
 HAL_Delay(1200);
 (void)ESP_Command("AT+CIPCLOSE\r\n","OK",3000);
 return 1U;
}

int main(void)
{
 uint32_t oled_tick=0, upload_tick=0, wifi_tick=0;
 HAL_Init();
 SystemClock_Config();
 MX_GPIO_Init();
 MX_CAN1_Init();
 MX_I2C2_Init();
 MX_USART3_UART_Init();

 CAN_StartReceive();
 OLED_Init();
 if(oled_ok) OLED_Update();

 wifi_ok=WiFi_Connect();
 oled_tick=upload_tick=wifi_tick=HAL_GetTick();

 while(1) {
 uint32_t now=HAL_GetTick();
 CAN_Read();

 if(oled_ok && (now-oled_tick)>=500U) {
 OLED_Update();
 oled_tick=now;
 }
 if(!wifi_ok && (now-wifi_tick)>=WIFI_RETRY_MS) {
 wifi_ok=WiFi_Connect();
 wifi_tick=HAL_GetTick();
 }
 if(wifi_ok && (now-upload_tick)>=UPLOAD_PERIOD_MS) {
 /*
 * Only try ThingSpeak when a recent CAN frame with valid AHT10
 * data is available. No CAN data is NOT a Wi-Fi failure.
 */
 if(rx.received && rx.aht_valid &&
 (HAL_GetTick()-rx.last_rx)<=CAN_TIMEOUT_MS) {
 (void)ThingSpeak_Send();

 /*
 * Do not clear wifi_ok just because an HTTP/TCP upload failed.
 * Keep Wi-Fi status separate from CAN/data/upload status.
 * The next scheduled upload will retry.
 */
 }
 upload_tick=HAL_GetTick();
 }
 HAL_Delay(10);
 }
}

void SystemClock_Config(void)
{
 RCC_OscInitTypeDef osc={0};
 RCC_ClkInitTypeDef clk={0};
 __HAL_RCC_PWR_CLK_ENABLE();
 __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
 osc.OscillatorType=RCC_OSCILLATORTYPE_HSI;
 osc.HSIState=RCC_HSI_ON;
 osc.HSICalibrationValue=RCC_HSICALIBRATION_DEFAULT;
 osc.PLL.PLLState=RCC_PLL_ON;
 osc.PLL.PLLSource=RCC_PLLSOURCE_HSI;
 osc.PLL.PLLM=8; osc.PLL.PLLN=180; osc.PLL.PLLP=RCC_PLLP_DIV2;
 osc.PLL.PLLQ=2; osc.PLL.PLLR=2;
 if(HAL_RCC_OscConfig(&osc)!=HAL_OK) Error_Handler();
 if(HAL_PWREx_EnableOverDrive()!=HAL_OK) Error_Handler();
 clk.ClockType=RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|
 RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
 clk.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK;
 clk.AHBCLKDivider=RCC_SYSCLK_DIV1;
 clk.APB1CLKDivider=RCC_HCLK_DIV4;
 clk.APB2CLKDivider=RCC_HCLK_DIV2;
 if(HAL_RCC_ClockConfig(&clk,FLASH_LATENCY_5)!=HAL_OK) Error_Handler();
}

static void MX_CAN1_Init(void)
{
 hcan1.Instance=CAN1;
 hcan1.Init.Prescaler=5;
 hcan1.Init.Mode=CAN_MODE_NORMAL;
 hcan1.Init.SyncJumpWidth=CAN_SJW_1TQ;
 hcan1.Init.TimeSeg1=CAN_BS1_13TQ;
 hcan1.Init.TimeSeg2=CAN_BS2_4TQ;
 hcan1.Init.TimeTriggeredMode=DISABLE;
 hcan1.Init.AutoBusOff=DISABLE;
 hcan1.Init.AutoWakeUp=DISABLE;
 hcan1.Init.AutoRetransmission=ENABLE;
 hcan1.Init.ReceiveFifoLocked=DISABLE;
 hcan1.Init.TransmitFifoPriority=DISABLE;
 if(HAL_CAN_Init(&hcan1)!=HAL_OK) Error_Handler();
}

static void MX_I2C2_Init(void)
{
 hi2c2.Instance=I2C2;
 hi2c2.Init.ClockSpeed=100000;
 hi2c2.Init.DutyCycle=I2C_DUTYCYCLE_2;
 hi2c2.Init.OwnAddress1=0;
 hi2c2.Init.AddressingMode=I2C_ADDRESSINGMODE_7BIT;
 hi2c2.Init.DualAddressMode=I2C_DUALADDRESS_DISABLE;
 hi2c2.Init.OwnAddress2=0;
 hi2c2.Init.GeneralCallMode=I2C_GENERALCALL_DISABLE;
 hi2c2.Init.NoStretchMode=I2C_NOSTRETCH_DISABLE;
 if(HAL_I2C_Init(&hi2c2)!=HAL_OK) Error_Handler();
}

static void MX_USART3_UART_Init(void)
{
 huart3.Instance=USART3;
 huart3.Init.BaudRate=115200;
 huart3.Init.WordLength=UART_WORDLENGTH_8B;
 huart3.Init.StopBits=UART_STOPBITS_1;
 huart3.Init.Parity=UART_PARITY_NONE;
 huart3.Init.Mode=UART_MODE_TX_RX;
 huart3.Init.HwFlowCtl=UART_HWCONTROL_NONE;
 huart3.Init.OverSampling=UART_OVERSAMPLING_16;
 if(HAL_UART_Init(&huart3)!=HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
 __HAL_RCC_GPIOH_CLK_ENABLE();
 __HAL_RCC_GPIOB_CLK_ENABLE();
 __HAL_RCC_GPIOC_CLK_ENABLE();
}

void Error_Handler(void)
{
 __disable_irq();
 while(1) { }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file,uint32_t line)
{
 (void)file;
 (void)line;
}
#endif
