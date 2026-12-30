/******************************************************************************/
/*                              Bibliotecas                                   */
/******************************************************************************/

#include <math.h>  //La utilizo solo para la el cálculo de altura ya que necesito usar el POW() para que no haya mucha variabilidad en la altura.

/******************************************************************************/
/*                 Direcciones de memoria del microcontrolador                */
/******************************************************************************/

#define SRAM_SIZE        ((uint32_t) 0x00005000)
#define SRAM_BASE        ((uint32_t) 0x20000000)
#define STACKINIT        ((interrupt_t)(SRAM_BASE + SRAM_SIZE))

#define USART1_BASE       ((uint32_t) 0x40013800)
#define I2C2_BASE         ((uint32_t) 0x40005800)
#define GPIOA_BASE        ((uint32_t) 0x40010800)
#define GPIOB_BASE        ((uint32_t) 0x40010C00)
#define GPIOC_BASE        ((uint32_t) 0x40011000)
#define RCC_BASE         ((uint32_t) 0x40021000)
#define AFIO_BASE        ((uint32_t) 0x40010000)
#define FLASH_BASE       ((uint32_t) 0x40022000)
#define SYSTICK_BASE     ((uint32_t) 0xE000E010)

/******************************************************************************/
/*                            Constantes BMP180                               */
/******************************************************************************/

#define BMP180_ADDR      ((uint8_t) 0x77)    // Direción I2C
#define BMP180_REG_CTRL    ((uint8_t) 0xF4)  // Registro de control
#define BMP180_REG_OUT_MSB ((uint8_t) 0xF6)	 // Registro donde comienza el resultado de la medición sin compensar
#define BMP180_CMD_TEMP    ((uint8_t) 0x2E)  // Comando para iniciar medición de temperatura
#define BMP180_CMD_PRESS   ((uint8_t) 0x34)  // Comando para inciar medición de presión, + (OSS << 6)
#define BMP180_OSS         3       			 // Oversampling (0–3)
#define P0 				   101325.0f  	     //Presión atmosférica del día de la zona en Pa
#define ALTITUDE_AVG_SAMPLES 50				 // Cantidad de muestras para el cálculo de altura promedio

/******************************************************************************/
/*                             Constantes I2C2                                */
/******************************************************************************/
#define WRITE            ((uint8_t)  0)
#define READ             ((uint8_t)  1)


/******************************************************************************/
/*                           Constantes del main                              */
/******************************************************************************/
#define DEBOUNCE_MS 	   300				// Intervalo de espera para el antirebote
#define DISPLAY_INTERVAL_MS 1000			// Intervalo en el que se muestran los valores en consola

/******************************************************************************/
/*                       Tipos de variables generales                         */
/******************************************************************************/

typedef int int32_t;
typedef short int16_t;
typedef char int8_t;
typedef unsigned int uint32_t;
typedef unsigned short uint16_t;
typedef unsigned char uint8_t;
typedef volatile uint32_t vuint32_t;
typedef volatile uint16_t vuint16_t;
typedef volatile uint8_t vuint8_t;

/******************************************************************************/
/*                 Estructuras de los registros de los periféricos            */
/******************************************************************************/

/*------------------------ Reset and Clock Control ---------------------------*/
typedef struct
{
  vuint32_t CR;
  vuint32_t CFGR;
  vuint32_t CIR;
  vuint32_t APB2RSTR;
  vuint32_t APB1RSTR;
  vuint32_t AHBENR;
  vuint32_t APB2ENR;
  vuint32_t APB1ENR;
  vuint32_t BDCR;
  vuint32_t CSR;
} RCC_TypeDef;

/*----------------- General Purpose and Alternate Function IO ----------------*/

typedef struct
{
  vuint32_t CRL;  //Todos los registros referidos al hardware tienen que ir con volatile porque no se modifican solo por programa, se modifican solos también.
  vuint32_t CRH;
  vuint32_t IDR;
  vuint32_t ODR;
  vuint32_t BSRR;
  vuint32_t BRR;
  vuint32_t LCKR;
} GPIO_TypeDef;

typedef struct
{
  vuint32_t EVCR;
  vuint32_t MAPR;
  vuint32_t EXTICR[4];
} AFIO_TypeDef;



/*---------------------- FLASH and Option Bytes Registers --------------------*/
typedef struct
{
  vuint32_t ACR;
  vuint32_t KEYR;
  vuint32_t OPTKEYR;
  vuint32_t SR;
  vuint32_t CR;
  vuint32_t AR;
  vuint32_t RESERVED;
  vuint32_t OBR;
  vuint32_t WRPR;
} FLASH_TypeDef;

/*----------------------------- SystemTick ----------------------------------*/
typedef struct
{
  vuint32_t CSR;
  vuint32_t RVR;
  vuint32_t CVR;
  const vuint32_t CALIB;
} SysTick_TypeDef;

/*------------------ Inter-integrated Circuit Interface ---------------------*/
typedef struct
{
  vuint16_t CR1;
  uint16_t RESERVED0;
  vuint16_t CR2;
  uint16_t RESERVED1;
  vuint16_t OAR1;
  uint16_t RESERVED2;
  vuint16_t OAR2;
  uint16_t RESERVED3;
  vuint16_t DR;
  uint16_t RESERVED4;
  vuint16_t SR1;
  uint16_t RESERVED5;
  vuint16_t SR2;
  uint16_t RESERVED6;
  vuint16_t CCR;
  uint16_t RESERVED7;
  vuint16_t TRISE;
  uint16_t RESERVED8;
} I2C_TypeDef;

/*--------- Universal Synchronous Asynchronous Receiver Transmitter ---------*/
typedef struct
{
  vuint16_t SR;
  uint16_t RESERVED0;
  vuint16_t DR;
  uint16_t RESERVED1;
  vuint16_t BRR;
  uint16_t RESERVED2;
  vuint16_t CR1;
  uint16_t RESERVED3;
  vuint16_t CR2;
  uint16_t RESERVED4;
  vuint16_t CR3;
  uint16_t RESERVED5;
  vuint16_t GTPR;
  uint16_t RESERVED6;
} USART_TypeDef;

/******************************************************************************/
/*                        Declaración de periféricos                          */
/******************************************************************************/
#define RcC					((RCC_TypeDef *) RCC_BASE)
#define GPIOA               ((GPIO_TypeDef *) GPIOA_BASE)
#define GPIOB               ((GPIO_TypeDef *) GPIOB_BASE)
#define GPIOC               ((GPIO_TypeDef *) GPIOC_BASE)
#define AfIO				((AFIO_TypeDef*) AFIO_BASE)
#define FLASH				((FLASH_TypeDef*) FLASH_BASE)
#define SYST				((SysTick_TypeDef*) SYSTICK_BASE)
#define I2C2                ((I2C_TypeDef *) I2C2_BASE)
#define UsART1              ((USART_TypeDef *) USART1_BASE)

/******************************************************************************/
/*                           ALIAS PARA BMP180                              */
/******************************************************************************/

typedef enum {
    ALTITUDE_REAL = 0,
    ALTITUDE_AVG
} altitude_mode_t;

typedef enum {
    hPa = 0,
    Pa
} pressure_unit_t;

typedef void(*interrupt_t)(void);

/******************************************************************************/
/*                          Declaración de funciones                          */
/******************************************************************************/

int main();

void PCLK_Config(void);
void GPIOA_Init(void);
uint32_t GPIOA_Read_Port(uint32_t port);
void GPIOB_Init(void);
void GPIOC_Init(void);

void SysTick_Handler(void);
void SysTick_Init(void);
uint32_t millis(void);
void delay_ms(uint32_t delay);

uint16_t Get_APB1_Clk_Freq(void);
uint16_t Get_APB2_Clk_Freq(void);

void I2C2_Init(void);
void I2C2_Start(void);
void I2C2_Stop(void);
void I2C2_Write_Address(uint8_t address, uint8_t ctrl_bit);
void I2C2_Write_Data(uint8_t data);
void I2C2_Read(uint8_t address, uint8_t *Buffer, uint8_t Buffer_Size);

void USART1_Init(void);
void USART1_Send_Char(int8_t ch);
void USART1_Send_String(int8_t *str);


void BMP180_Read(uint8_t reg, uint8_t *buffer, uint8_t size);
void BMP180_Read_Calibration(void);
int32_t BMP180_Read_UT(void);
int32_t BMP180_Get_Temperature(void);
int32_t BMP180_Read_UP(void);
int32_t BMP180_Get_Pressure(void);
float BMP180_Get_Altitude(int32_t pressure);
float BMP180_Get_Altitude_MS(int32_t pressure, altitude_mode_t mode);

void Int_To_String(int32_t value, int8_t *str);
void Float_To_String(float value, int8_t *str, int32_t decimals);
void Display_Values(int8_t *presion, int8_t *temperatura, int8_t *altura, pressure_unit_t pressure_unit, altitude_mode_t mode);

/******************************************************************************/
/*                     Tabla de vectores de interrupción                      */
/******************************************************************************/

const interrupt_t vector_table[] __attribute__ ((section(".vtab"))) = {
	STACKINIT,                 //  0  0x0000_0000 Stack Pointer
	(interrupt_t) main,        //  1  0x0000_0004 Reset
	0,                         //  2  0x0000_0008 NMI
	0,                         //  3  0x0000_000C HardFault
	0,                         //  4  0x0000_0010 MemManage
	0,                         //  5  0x0000_0014 BusFault
	0,                         //  6  0x0000_0018 UsageFault
	0,                         //  7  0x0000_001C Reserved
	0,                         //  8  0x0000_0020 Reserved
	0,                         //  9  0x0000_0024 Reserved
	0,                         // 10  0x0000_0028 Reserved
	0,                         // 11  0x0000_002C SVCall
	0,                         // 12  0x0000_0030 Debug Monitor
	0,                         // 13  0x0000_0034 Reserved
	0,                         // 14  0x0000_0038 PendSV
	SysTick_Handler,           // 15  0x0000_003C SysTick
};


/******************************************************************************/
/*                             Variables globales                             */
/******************************************************************************/

/* Systick */
vuint32_t tick = 0;

/* Main */
vuint32_t last_time_measure = 0;
vuint32_t last_time_display = 0;
vuint32_t last_time0 = 0;
vuint32_t last_time1 = 0;

/* Coeficientes de calibración BMP180 */
int16_t AC1, AC2, AC3;
uint16_t AC4, AC5, AC6;
int16_t B1, B2, MB, MC, MD;
int32_t B5;   // Variable intermedia (temperatura)



int main(void)
{
	int32_t presion, presionHPa;

	float temperatura, altura;

	int8_t presion_str[12], temperatura_str[12], altura_str[12];

	uint32_t measure_interval_ms = 1000;

	pressure_unit_t pressure_unit;

	altitude_mode_t altitude_mode;

	/*Inicialización de periféricos*/

	GPIOA_Init();
	GPIOB_Init();
	GPIOC_Init();

	PCLK_Config();

	SysTick_Init();

	I2C2_Init();

	USART1_Init();

	/*Lectura de coeficientes de calibración BMP180*/

	BMP180_Read_Calibration();

	/*Inicialización de intervalo de mediciones*/

	measure_interval_ms = DISPLAY_INTERVAL_MS/ALTITUDE_AVG_SAMPLES;

	for(;;){

		if (millis() - last_time_measure > measure_interval_ms) 		//Se utiliza como delay no bloqueante
		{
			last_time_measure = millis();

			/*Guardo los valores medidos por el sensor BMP180*/

			presion = BMP180_Get_Pressure();
			presionHPa = presion/100.0f;								//Transforma la presión a hPa
			temperatura = BMP180_Get_Temperature()/10.0f;
			altura = BMP180_Get_Altitude_MS(presion, altitude_mode);
		}

		if (millis() - last_time_display > DISPLAY_INTERVAL_MS)			//Se utiliza como delay no bloqueante
		{
			last_time_display = millis();

			/*Se realiza la conversión de presion, temperatura y altura a variables tipo string*/

			if (pressure_unit == Pa) Int_To_String(presion, presion_str);
			else Int_To_String(presionHPa, presion_str);
			Float_To_String(temperatura, temperatura_str,1);
			Float_To_String(altura, altura_str,1);

			/*Muestra en consola de los valores obtenidos*/

			Display_Values(presion_str, temperatura_str, altura_str, pressure_unit, altitude_mode);

			/*Hago titilar el led de la Blue Pill para indicar que el programa está corriendo*/

			GPIOC->ODR ^= (1 << 13);
		}


		/*Hago polling del pulsador 0*/

		if (GPIOA_Read_Port(0))
		{
			if (millis() - last_time0 > DEBOUNCE_MS)					//Se utiliza como delay no bloqueante y sistema de antirebote
			{
				last_time0 = millis();

				if ( altitude_mode == ALTITUDE_REAL) altitude_mode = ALTITUDE_AVG;
				else altitude_mode = ALTITUDE_REAL;
			}
		}

		/*Hago polling del pulsador 1*/

		if (GPIOA_Read_Port(1))
		{
			if (millis() - last_time1 > DEBOUNCE_MS)					//Se utiliza como delay no bloqueante y sistema de antirebote
			{
				last_time1 = millis();

				if ( pressure_unit == Pa) pressure_unit = hPa;
				else pressure_unit = Pa;
			}
		}
	}

	return 0;
}

void GPIOA_Init(void)
{
	/*Esta función inicializa el GPIOA*/

	RcC->APB2ENR |= (1 << 2);            //Habilito clock de GPIO A

	GPIOA->CRL &= ~(0xFF << 0);        		 //Limpio los bits de configuracion de PA0 y PA1
	GPIOA->CRL |= (0b1000 << 0);             //Configuro PA0 como input pull-up/pull-down
	GPIOA->CRL |= (0b1000 << 4);             //Configuro PA1 como input pull-up/pull-down
	GPIOA->ODR &= ~(1 << 0);    			 // PA0 Pull-down
	GPIOA->ODR &= ~(1 << 1);    			 // PA1 Pull-down
}

uint32_t GPIOA_Read_Port(uint32_t port)
{
	/*Esta lee el puerto (port) correspondiente del GPIOA*/
	return (GPIOA->IDR & (1 << port));
}

void GPIOB_Init(void)
{
	/*Esta función inicializa el GPIOB*/

	RcC->APB2ENR |= (1 << 3);                  //Habilito clock de GPIO B

	RcC->APB2ENR |= (1 << 0);   				   // AFIO (IMPORTANTE)

	/* Configuraciones USART1*/

	RcC->APB2ENR |= (1 << 14);                 	   //Habilito clock de USART1

	AfIO->MAPR |= (1 << 2);                   //Mapeo USART1 PB6->Tx, PB7->Rx
	GPIOB->CRL &= ~(0xFF << 24);       		  //Limpio los bits de configuracion de PB6 y PB7
	GPIOB->CRL |= (0b1011 << 24);             //Configuro PB6 (Tx) como alternate function output push pull
	GPIOB->CRL |= (0b0100 << 28);             //Configuro PB7 (Rx) como floating input

	/* Configuraciones I2C2*/

	RcC->APB1ENR |= (1 << 22);			   			  //Habilito clock de I2C2

	GPIOB->CRH |= ((0b1111 << 8) | (0b1111 << 12));  //Configuro PB10 (SCL) y PB11 (SDA) como alternative function output max speed 50 MHz, open drain
}

void GPIOC_Init(void)
{
	/*Esta función inicializa el GPIOC*/

	RcC->APB2ENR |= (1 << 4);                  //Habilito clock de GPIO C

	GPIOC->CRH &= ~(0b1111 << 20);
	GPIOC->CRH |= (0b0011 << 20);			  //Configuro PC13 como General purpose output push-pull, Output mode, max speed 50 MHz.
}

void PCLK_Config(void)
{
	/*Esta función configura los clocks PLCK1 y PLCK2*/

	RcC->CR   |= (1 << 16);						// Habilito HSE
	while (!((RcC->CR) & (1 << 17)));			// Espero a que HSE esté bloqueado

	RcC->CR   &= ~(1 << 24);					// Deshabilito PLL
	RcC->CFGR &= ~(0b1111 << 18);				// Limpio bits 21:18
	RcC->CFGR |= (0b0111 << 18);				// Seteo PLLMULL en 9. Seteo PLL output clock en 72 Mhz
	RcC->CFGR |=  (1 << 16);					// Selecciono HSE como PLL source clock
	RcC->CR   |=  (1 << 24);					// Habilito PLL
	while (!((RcC->CR) & (1 << 25)));				// Espero a que el PLL esté bloqueado

	FLASH->ACR |= (0b010 << 0);					// Seteo FLASH WAIT STATE en 2
	RcC->CFGR &= ~(1 << 7);						// Seteo AHB HPRE division en 1. Seteo AHB clock en 72 Mhz
	RcC->CFGR &= ~(0b111 << 8);					// Limpio bits 10:8
    RcC->CFGR |=  (0b100 << 8);             	// Seteo APB1 PPRE1 division en 2. Seteo APB1 clock en 36 Mhz
    RcC->CFGR &= ~(0b111 << 11);				// Limpio bits 13:11
    RcC->CFGR |=  (0b000 << 11);            	// Seteo APB2 PPRE2 division en 1. Seteo APB2 clock en 72 Mhz

    RcC->CFGR &= ~(0b11 << 0);					// Limpio bits 1:0
	RcC->CFGR |= (0b10 << 0);					// Selecciono PLL clock como system clock
	while (!((RcC->CFGR) & (0b10 << 2)));		// Espero a que se seleccione el PLL clock}
}

void SysTick_Init(void){
	/*Esta función inicializa el systick para que cuente cada 1ms*/

	SYST->RVR = 8999; // RVR = SYSCLK*TickPeriod - 1, TickPeriod = 1mS
	SYST->CSR = 0;
	SYST->CSR |= 0x03; //Clksrc = 0 -> SYSCLK = (HCLK/8), HCLK = 72MHz
	SYST->CVR = 0;
}

void SysTick_Handler(void)
{
	/*Esta función aumenta la cuenta del systick*/
	tick++;
}

uint32_t millis(void)
{
	/*Esta función retorna el valor actual de la cuenta del systick*/
	return tick;
}

void delay_ms(uint32_t ms)
{
	/*Esta función realiza un delay de ms*/
    uint32_t t0 = millis();
    while ((millis() - t0) < ms)
    {
        ; // Espera bloqueante
    }
}

uint16_t Get_APB1_Clk_Freq(void)
{
	/*Esta función retorna el valor de la frecuencia del clock asociado a APB1 en MHz*/

	uint16_t HPRE = 0;
	uint16_t PPRE1 = 0;
	uint16_t PLLMUL = 0;
	uint32_t tmpreg = 0;
	uint16_t HSE = 8;

	//Guardo el valor de PLLMUL

	tmpreg = (RcC->CFGR) & (0b1111 << 18);

	switch(tmpreg)
	{
		case (0b0010 << 18):
			PLLMUL = 4;
			break;
		case (0b0011 << 18):
			PLLMUL = 5;
			break;
		case (0b0100 << 18):
			PLLMUL = 6;
			break;
		case (0b0101 << 18):
			PLLMUL = 7;
			break;
		case (0b0110 << 18):
			PLLMUL = 8;
			break;
		case (0b0111 << 18):
			PLLMUL = 9;
			break;
	}

	//Guardo el valor de PPRE1

	tmpreg = (RcC->CFGR) & (0b111 << 8);

	switch(tmpreg)
	{
		case (0b100 << 8):
			PPRE1 = 2;
			break;
		case (0b101 << 8):
			PPRE1 = 4;
			break;
		case (0b110 << 8):
			PPRE1 = 8;
			break;
		case (0b111 << 8):
			PPRE1 = 16;
			break;
		default:
			PPRE1 = 1;
			break;
	}

	//Guardo el valor de HPRE

	tmpreg = (RcC->CFGR)  & (0b1111 << 4);

	switch(tmpreg)
	{
		case (0b1000 << 4):
			HPRE = 2;
			break;
		case (0b1001 << 4):
			HPRE = 4;
			break;
		case (0b1010 << 4):
			HPRE = 8;
			break;
		case (0b1011 << 4):
			HPRE = 16;
			break;
		case (0b1100 << 4):
			HPRE = 64;
			break;
		case (0b1101 << 4):
			HPRE = 128;
			break;
		case (0b1110 << 4):
			HPRE = 256;
			break;
		case (0b1111 << 4):
			HPRE = 512;
			break;
		default:
			HPRE = 1;
			break;
	}

	//Realizo el calculo de la frecuencia de PLCK1

	return ((HSE*PLLMUL)/HPRE)/PPRE1;

}

uint16_t Get_APB2_Clk_Freq(void)
{
	/*Esta función retorna el valor de la frecuencia del clock asociado a APB2 en MHz*/

	uint16_t HPRE = 0;
	uint16_t PPRE2 = 0;
	uint16_t PLLMUL = 0;
	uint32_t tmpreg = 0;
	uint16_t HSE = 8;

	//Guardo el valor de PLLMUL

	tmpreg = (RcC->CFGR) & (0b1111 << 18);

	switch(tmpreg)
	{
		case (0b0010 << 18):
			PLLMUL = 4;
			break;
		case (0b0011 << 18):
			PLLMUL = 5;
			break;
		case (0b0100 << 18):
			PLLMUL = 6;
			break;
		case (0b0101 << 18):
			PLLMUL = 7;
			break;
		case (0b0110 << 18):
			PLLMUL = 8;
			break;
		case (0b0111 << 18):
			PLLMUL = 9;
			break;
	}

	//Guardo el valor de PPRE2

	tmpreg = (RcC->CFGR) & (0b111 << 11);

	switch(tmpreg)
	{
		case (0b100 << 8):
			PPRE2 = 2;
			break;
		case (0b101 << 8):
			PPRE2 = 4;
			break;
		case (0b110 << 8):
			PPRE2 = 8;
			break;
		case (0b111 << 8):
			PPRE2 = 16;
			break;
		default:
			PPRE2 = 1;
			break;
	}

	//Guardo el valor de HPRE

	tmpreg = (RcC->CFGR)  & (0b1111 << 4);

	switch(tmpreg)
	{
		case (0b1000 << 4):
			HPRE = 2;
			break;
		case (0b1001 << 4):
			HPRE = 4;
			break;
		case (0b1010 << 4):
			HPRE = 8;
			break;
		case (0b1011 << 4):
			HPRE = 16;
			break;
		case (0b1100 << 4):
			HPRE = 64;
			break;
		case (0b1101 << 4):
			HPRE = 128;
			break;
		case (0b1110 << 4):
			HPRE = 256;
			break;
		case (0b1111 << 4):
			HPRE = 512;
			break;
		default:
			HPRE = 1;
			break;
	}

	//Realizo el calculo de la frecuencia de PLCK2

	return ((HSE*PLLMUL)/HPRE)/PPRE2;

}

void I2C2_Init()
{
	/*Esta función inicializa los parámetros necesarios para que el bus I2C2 se utilice en módo estándar y habilita su uso en los pines PB6(SCL) y PB7(SDA)*/

	uint32_t plck1_freq = 0;
	uint32_t tw_slch = 4, tr_scl = 1;  // Tw(SCLH) = 4 uS (min), Tr(SCL) = 1000 nS = 1uS (max)

	/*Habilito clock I2C2*/

	RcC->APB1ENR |= (1 << 22);

	/*Configuro periférico I2C2*/

	/*---------------------------- Configuración I2C2 CR2  ------------------------*/

	/*Realizo un software reset de I2C2*/

	I2C2->CR1 |= (1 << 15);
	I2C2->CR1 &= ~(1 << 15);



	I2C2->CR1 &= ~(1 << 0);				//Deshabilito periferico I2C2
	I2C2->CR2 &= ~(0b111111 << 0); 		//Limpio los bits del campo FREQS[5:0] en CR2
	plck1_freq = Get_APB1_Clk_Freq();
	I2C2->CR2 |= plck1_freq;            //Seteo input clock de I2C2 a 36 MHz (igual que APB1)

	/*---------------------------- Configuración I2C2 CCR ------------------------*/
	/*CCR = (Tr(SCL) + Tw(SCLH)) / Tpclk1 */
	I2C2->CCR = 0;                //Limpio los bits del registro CCR, por default queda en standard mode I2C
	I2C2->CCR |= (tw_slch + tr_scl)*plck1_freq;

	/*-------------------------- I2C2 TRISE Configuration ----------------------*/
	/*TRISE = (Tr(SCL) / Tpclk1) + 1 */
	I2C2->TRISE &= ~(0b111111 << 0);               //Limpio bits asociados a TRISE
	I2C2->TRISE |= (tr_scl*plck1_freq)+1;          //Asigno el TRISE correspondiente


	I2C2->CR1 |= (1 << 0);                    	   //Habilito periferico I2C2

	//En este caso uso el microcontrolador como maestro puro, por lo que no tengo necesidad de configurar el I2C2_OAR1
}

void I2C2_Start(void){
    /*Esta funcion genera la condicion de inicio de I2C2*/

    I2C2->CR1 |= (1 << 10);                    //Seteo bit ACK, para que cuando reciba un byte envíe ACK.
    I2C2->CR1 |= (1 << 8);                     //Seteo para generar condicion de inicio
    while(!(I2C2->SR1 & (1 << 0)));            //Espero a que se genere la condicion de inicio (leo start bit)
}

void I2C2_Stop(void){
    /*Esta funcion genera la condicion de parada.*/

    I2C2->CR1 |= (1<< 9);                      //Seteo bit para generar condicion de parada
}

void I2C2_Write_Address(uint8_t address, uint8_t ctrl_bit){
    /*Envia la direccion por I2C2 junto con el bit de control que indica lectura o escritura.
     Lectura: ctrl_bit = 1,  Escritura: ctrl_bit = 0*/


    uint32_t aux;
    aux = 0;
    I2C2->DR = 0x000000FF & ((address << 1) | ctrl_bit);         //Envio address con bit de control
    while(!(I2C2->SR1 & (1 << 1)));          //Espero a que termine la transmisión (bit ADDR seteado)
    aux = I2C2->SR1 | I2C2->SR2;    		 //El master espera que se lean los registros SR1 y SR2 (limpio bit ADDR), solo importa la lectura no el resultado, se usa para limpiar flags
}

void I2C2_Write_Data(uint8_t data){
    /*Envia data por I2C2. Debe haberse enviado la direccion previamente para recibir el acknowledge que indica el inicio de transmision de datos*/

    while(!(I2C2->SR1 & (1 << 7)));            //Espero hasta que el registro de datos y el registro de desplazamiento esten vacios y se reciba ack (bit TxE = 1)
    I2C2->DR = 0x000000FF & data;              //Envio data
    while(!(I2C2->SR1 & (1 << 2)));            //Espero a que se complete la transmision de data (bit BTF)
}

void I2C2_Read(uint8_t address, uint8_t *Buffer, uint8_t Buffer_Size){
    /*Esta función  realiza la lectura del dato alojado en la dirección (address) y lo guarda en la variable Buffer*/

    uint8_t Current_Size = Buffer_Size;
    uint32_t aux;
    aux = 0;

    //Si solo se lee un byte
    if(Buffer_Size == 1){
        I2C2_Start();
        I2C2->DR = 0x000000FF & ((address << 1) | READ);           // Envio la dirección con bit de lectura
        while(!(I2C2->SR1 & (1 << 1)));               // Espero a que termine la transmision (bit ADDR seteado)
        I2C2->CR1 &= ~(1 << 10);                      // Limpio el bit ack
        aux = I2C2->SR1 | I2C2->SR2;     			  // Leo los registros SR1 y SR2 (limpio bit ADDR)
        I2C2_Stop();                                  // Detengo I2C2 (se detiene luego de leer el ultimo byte)
        while(!(I2C2->SR1 & (1 << 6)));               // Espero a que se setee el bit RXNE (DR lleno)

        Buffer[0] = I2C2->DR;
    }
    else{
        I2C2_Start();
        I2C2_Write_Address(address, READ);
        while(Current_Size > 2){
            while(!(I2C2->SR1 & (1 << 6)));                    // Espero a que se setee el bit RXNE (DR lleno)
            Buffer[Buffer_Size - Current_Size] = I2C2->DR;     // Copio el caracter actual en el buffer
            I2C2->CR1 |= (1 << 10);                            // Genero un ACK
            Current_Size--;
        }
        while(!(I2C2->SR1 & (1 << 6)));                        // Espero a que se setee el bit RXNE (DR LLENO)
        Buffer[Buffer_Size - Current_Size] = I2C2->DR;         // Copio el caracter actual en el buffer
        I2C2->CR1 &= ~(1 << 10);                               // Genero NACK
        I2C2_Stop();                                           // Detengo I2C2 (se detiene luego de leer el ultimo byte)
        Current_Size--;
        while(!(I2C2->SR1 & (1 << 6)));                        // Espero a que se setee el bit RXNE (DR lleno)
        Buffer[Buffer_Size - Current_Size] = I2C2->DR;         // Copio el caracter actual en el buffer
    }
}

void USART1_Init(void){

    /*Esta funcion configura USART1 para su uso. Velocidad de transmision: 9600 bps, sin bit de paridad, 1 solo bit de stop*/

	uint32_t plck2 = 0;
	uint32_t baudrate = 9600;
	uint16_t int_part = 0;
	float frac = 0;
	uint16_t frac4 = 0;
	float usartdiv = 0;  //Divisor de frecuencia de usart1 para generar los baud rates deseados

    RcC->APB2ENR |= (1 << 3);                  	   //Habilito clock de GPIO B
    RcC->APB2ENR |= (1 << 14);                 	   //Habilito clock de USART1
    RcC->APB2ENR |= (1 << 0);   		    	   // AFIO (IMPORTANTE)

    /*Remapeo pines de UART1*/
    AfIO->MAPR |= (1 << 2);                   	   //Mapeo USART1 PB6->Tx, PB7->Rx
    GPIOB->CRL &= ~(0xFF << 24);        		   //Limpio los bits de configuracion de PB6 y PB7
    GPIOB->CRL |= (0b1011 << 24);            	   //Configuro PB6 (Tx) como alternate function output push pull
    GPIOB->CRL |= (0b0100 << 28);            	   //Configuro PB7 (Rx) como floating input

    /*Configuro baudrate*/

    plck2 = Get_APB2_Clk_Freq()*1000000;  	       //Multiplico por 1000000 para tener el valor en Hz
	usartdiv = plck2/(16*baudrate);
	int_part = (uint16_t)usartdiv;
	frac = (usartdiv - (float)int_part);
	frac4 = (uint16_t)(frac*16); 		 	       //Multiplico por 16 porque la fracción debe ser un valor de 4 bits.

    UsART1->BRR = (int_part << 4) | frac4;         //Configuro baudrate a 9600 bps, 12 bits de mantisa y 4 de fraccion
    //UsART1->BRR = (468 << 4) | 12;               //Configuro baudrate a 9600 bps

    /*Configuro largo de trama, bit de stop*/
    UsART1->CR1 = 0;                           	   //Limpio registro
    UsART1->CR1 &= ~(1 << 12);                 	   //Defino 8 bits de datos
    UsART1->CR2 = 0;                               //1 bit de stop, clock de UART2 deshabilitado
    UsART1->CR3 = 0;

    /*Habilito transmisión y recepción por USART1*/
    UsART1->CR1 |= (1 << 3);                       //Habilito transmision
    UsART1->CR1 |= (1 << 2);                       //Habilito recepcion

    /*Enciendo USART1*/
    UsART1->CR1 |= (1 << 13);
}

void USART1_Send_Char(int8_t ch){
    /*Esta función envia 1 solo caracter (1 byte) por USART1*/

    while(!(UsART1->SR & (1 << 7)));   		//Espero a que el registro DR este vacio (bit TXE = 1)

    if (ch == '\n') USART1_Send_Char('\r'); //Esto es para que la consola serial ejecute correctamente el \n

    UsART1->DR = 0x000000FF & ch;           //Escribo el caracter en el registro DR. Luego pasa al registro de desplazamiento y sale por Tx.
    while(!(UsART1->SR & (1 << 6))); 		// Bit TC (Transmisión completa)
}

void USART1_Send_String(int8_t *str){
    /*Esta funcion recibe un puntero a un string, y se envian los caracteres uno por uno hasta encontrar el caracter \0*/

    while(*str){
        USART1_Send_Char(*str);
        str++;
    }
}

void Display_Values(int8_t *presion, int8_t *temperatura, int8_t *altura, pressure_unit_t pressure_unit, altitude_mode_t mode)
{
	/*Esta función muestra de manera ordenada los datos de presión, temperatura y altura en la consola USART1*/

	//Limpiar consola
	USART1_Send_String("\033[2J\033[H");

	USART1_Send_String("Presi");
	USART1_Send_Char(0xC3);
	USART1_Send_Char(0xB3);
	USART1_Send_String("n: ");
	USART1_Send_String(presion);
	USART1_Send_Char(' ');
	if (pressure_unit == Pa) USART1_Send_String("Pa");
	else USART1_Send_String("HPa");
	USART1_Send_String("\n\n");
	USART1_Send_String("Temperatura: ");
	USART1_Send_String(temperatura);
	USART1_Send_Char(' ');
	USART1_Send_Char(0xC2);
	USART1_Send_Char(0xB0);
	USART1_Send_Char('C');
	if (mode == ALTITUDE_AVG) USART1_Send_String("\n\nAltura promedio: ");
	else USART1_Send_String("\n\nAltura en tiempo real: ");
	USART1_Send_String(altura);
	USART1_Send_String(" m");
	USART1_Send_String("\n\n");
}

void Int_To_String(int32_t value, int8_t *str)
{
	/* Esta función convierte un valor entero a string*/

    char buffer[12];
    int i = 0;
    int is_negative = 0;

    if (value == 0) {
        str[0] = '0';
        str[1] = '\0';
        return;
    }

    if (value < 0) {
        is_negative = 1;
        value = -value;
    }

    while (value > 0) {
        buffer[i++] = (value % 10) + '0';
        value /= 10;
    }

    if (is_negative) {
        buffer[i++] = '-';
    }

    int j = 0;
    while (i > 0) {
        str[j++] = buffer[--i];
    }

    str[j] = '\0';
}

void Float_To_String(float value, int8_t *str, int32_t decimals)
{
	/* Esta función convierte un valor flotante a string*/
	int32_t int_part = 0;
	int32_t digit = 0;
	float frac = 0;
	int8_t int_str[12];
	int8_t *p;

    if (value < 0) {
        *str++ = '-';
        value = -value;
    }

    int_part = (int32_t)value;
    frac = value - (float)int_part;

    Int_To_String(int_part, int_str);

    p = int_str;

    while (*p) {
        *str++ = *p++;
    }

    *str++ = '.';

    for (int32_t i = 0; i < decimals; i++) {
        frac *= 10.0f;
        digit = (int32_t)frac;
        *str++ = digit + '0';
        frac -= digit;
    }

    *str = '\0';
}

void BMP180_Read(uint8_t reg, uint8_t *buffer, uint8_t size)
{
	/*Esta función lee el dato guardado en el registro (reg) del BMP180 y lo guarda en el buffer*/

    I2C2_Start();
    I2C2_Write_Address(BMP180_ADDR, WRITE);
    I2C2_Write_Data(reg);
    I2C2_Stop();

    I2C2_Read(BMP180_ADDR, buffer, size);
}

void BMP180_Read_Calibration(void)
{
	/*Esta función  lee los coeficientes de calibración almacenados en la memoria interna del BMP180*/

    uint8_t buf[22];

    BMP180_Read(0xAA, buf, 22);

    AC1 = (buf[0] << 8) | buf[1];
    AC2 = (buf[2] << 8) | buf[3];
    AC3 = (buf[4] << 8) | buf[5];
    AC4 = (buf[6] << 8) | buf[7];
    AC5 = (buf[8] << 8) | buf[9];
    AC6 = (buf[10] << 8) | buf[11];
    B1  = (buf[12] << 8) | buf[13];
    B2  = (buf[14] << 8) | buf[15];
    MB  = (buf[16] << 8) | buf[17];
    MC  = (buf[18] << 8) | buf[19];
    MD  = (buf[20] << 8) | buf[21];
}

int32_t BMP180_Read_UT(void)
{
	/*Esta función  lee el valor de temperatura sin compensar del BMP180*/

    uint8_t buf[2];

    I2C2_Start();
    I2C2_Write_Address(BMP180_ADDR, WRITE);
    I2C2_Write_Data(BMP180_REG_CTRL);
    I2C2_Write_Data(BMP180_CMD_TEMP);
    I2C2_Stop();

    delay_ms(5);

    BMP180_Read(BMP180_REG_OUT_MSB, buf, 2);

    return (buf[0] << 8) | buf[1];
}

int32_t BMP180_Get_Temperature(void)
{
	/*Esta función realiza el cálculo de la temperatura con los coeficientes de calibración*/

    int32_t UT = BMP180_Read_UT();
    int32_t X1, X2;

    X1 = ((UT - AC6) * AC5) >> 15;
    X2 = (MC << 11) / (X1 + MD);
    B5 = X1 + X2;

    return (B5 + 8) >> 4;
}

int32_t BMP180_Read_UP(void)
{
	/*Esta función  lee el valor de presión sin compensar del BMP180*/

	uint8_t buf[3];

	I2C2_Start();
	I2C2_Write_Address(BMP180_ADDR, WRITE);
	I2C2_Write_Data(BMP180_REG_CTRL);
	I2C2_Write_Data(BMP180_CMD_PRESS + (BMP180_OSS << 6));
	I2C2_Stop();

	// Tiempo de conversión según OSS seleccionado
	switch (BMP180_OSS) {
		case 0: delay_ms(5);  break;
		case 1: delay_ms(8);  break;
		case 2: delay_ms(14); break;
		case 3: delay_ms(26); break;
	}

	BMP180_Read(BMP180_REG_OUT_MSB, buf, 3);


	return (((int32_t)buf[0] << 16) |
			((int32_t)buf[1] << 8)  |
			 (int32_t)buf[2]) >> (8 - BMP180_OSS);
}


int32_t BMP180_Get_Pressure(void)
{
	/*Esta función realiza el cálculo de la presión con los coeficientes de calibración*/

    int32_t UP = BMP180_Read_UP();
    int32_t B6, X1, X2, X3, B3;
    uint32_t B4, B7;

    B6 = B5 - 4000;

    X1 = (B2 * (B6 * B6 >> 12)) >> 11;
    X2 = (AC2 * B6) >> 11;
    X3 = X1 + X2;
    B3 = (((AC1 * 4 + X3) << BMP180_OSS) + 2) >> 2;

    X1 = (AC3 * B6) >> 13;
    X2 = (B1 * (B6 * B6 >> 12)) >> 16;
    X3 = ((X1 + X2) + 2) >> 2;
    B4 = (AC4 * (uint32_t)(X3 + 32768)) >> 15;

    B7 = ((uint32_t)UP - B3) * (50000 >> BMP180_OSS);

    if (B7 < 0x80000000)
        return (B7 * 2) / B4;
    else
        return (B7 / B4) * 2;
}

float BMP180_Get_Altitude(int32_t pressure)
{
	/*Esta retorna el valor de la altura utilizando el valor de presión del BMP180*/

    //Devuelve altura en metros (m)
    return 44330.0f * (1.0f - powf((float)pressure / P0, 0.1903f));

}

float BMP180_Get_Altitude_MS(int32_t pressure, altitude_mode_t mode)
{
	/*Esta retorna el valor de la altura utilizando el valor de presión del BMP180,
	Se puede seleccionar mode = ALTITUDE_REAL para mostrar la altura en tiempo real
	o mode = ALTITUDE_AVG para mostrar la altura de un promedio de 50 muestras*/

    static float buffer[ALTITUDE_AVG_SAMPLES];
    static uint8_t index = 0;
    static uint8_t count = 0;
    static float sum = 0.0f;

    float altitude = BMP180_Get_Altitude(pressure);

    if (mode == ALTITUDE_REAL)
    {
        return altitude;
    }

    // Promedio
    if (count < ALTITUDE_AVG_SAMPLES)
    {
        buffer[index] = altitude;
        sum += altitude;
        count++;
    }
    else
    {
        sum -= buffer[index];
        buffer[index] = altitude;
        sum += altitude;
    }

    index++;
    if (index >= ALTITUDE_AVG_SAMPLES)
        index = 0;

    return sum / count;
}





