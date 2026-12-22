	/******************************************************************************************************************
	@File:  	CLCD I2C Chip PCF8574
	@Author:  Khue Nguyen
	@Website: khuenguyencreator.com
	@Youtube: https://www.youtube.com/channel/UCt8cFnPOaHrQXWmVkk-lfvg
	Huong dan su dung:
	- Su dung thu vien HAL
	- Khoi tao bien LCD: CLCD_I2C_Name LCD1;
	- Khoi tao LCD do: CLCD_I2C_Init(&LCD1,&hi2	c1,0x4e,20,4);
	- Su dung cac ham phai truyen dia chi cua LCD do: 
	CLCD_I2C_SetCursor(&LCD1, 0, 1);
	CLCD_I2C_WriteString(&LCD1,"hello anh em ");
	******************************************************************************************************************/
	#include "CLCD_I2C.h"
	
	//************************** Low Level Function ****************************************************************//
	static void CLCD_Delay(uint16_t Time)
	{
		HAL_Delay(Time);
	}
	static void CLCD_Send4Bits(uint8_t nibble)
	{
	  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8,  (nibble & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET); // D4 = PB8
	  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9,  (nibble & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET); // D5 = PB9
	  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, (nibble & 0x04) ? GPIO_PIN_SET : GPIO_PIN_RESET); // D6 = PB12
	  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5,  (nibble & 0x08) ? GPIO_PIN_SET : GPIO_PIN_RESET); // D7 = PB5

	  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);   // E = 1
	  for (volatile int i = 0; i < 200; i++);
	  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET); // E = 0
	  for (volatile int i = 0; i < 200; i++);
	}

	static void CLCD_WriteI2C(CLCD_I2C_Name* LCD, uint8_t Data, uint8_t Mode)
	{
	  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, (Mode == CLCD_DATA) ? GPIO_PIN_SET : GPIO_PIN_RESET);
	  CLCD_Send4Bits(Data >> 4);
	  CLCD_Send4Bits(Data & 0x0F);
	}
	
	
	//************************** High Level Function ****************************************************************//
	void CLCD_I2C_Init(CLCD_I2C_Name* LCD, void* hi2c_CLCD, uint8_t Address, uint8_t Columns, uint8_t Rows)
	{
		LCD->I2C = hi2c_CLCD;
		LCD->ADDRESS = Address;
		LCD->COLUMS = Columns;
		LCD->ROWS = Rows;
		
		LCD->FUNCTIONSET = LCD_FUNCTIONSET|LCD_4BITMODE|LCD_2LINE|LCD_5x8DOTS;
		LCD->ENTRYMODE = LCD_ENTRYMODESET|LCD_ENTRYLEFT|LCD_ENTRYSHIFTDECREMENT;
		LCD->DISPLAYCTRL = LCD_DISPLAYCONTROL|LCD_DISPLAYON|LCD_CURSOROFF|LCD_BLINKOFF;
		LCD->CURSORSHIFT = LCD_CURSORSHIFT|LCD_CURSORMOVE|LCD_MOVERIGHT;
		LCD->BACKLIGHT = LCD_BACKLIGHT;
	
		CLCD_Delay(50);
		CLCD_WriteI2C(LCD, 0x33, CLCD_COMMAND);
	//	CLCD_Delay(5);
		CLCD_WriteI2C(LCD, 0x33, CLCD_COMMAND);
		CLCD_Delay(5);
		CLCD_WriteI2C(LCD, 0x32, CLCD_COMMAND);
		CLCD_Delay(5);
		CLCD_WriteI2C(LCD, 0x20, CLCD_COMMAND);
		CLCD_Delay(5);
		
		CLCD_WriteI2C(LCD, LCD->ENTRYMODE,CLCD_COMMAND);
		CLCD_WriteI2C(LCD, LCD->DISPLAYCTRL,CLCD_COMMAND);
		CLCD_WriteI2C(LCD, LCD->CURSORSHIFT,CLCD_COMMAND);
		CLCD_WriteI2C(LCD, LCD->FUNCTIONSET,CLCD_COMMAND);
		
		CLCD_WriteI2C(LCD, LCD_CLEARDISPLAY,CLCD_COMMAND);
		CLCD_WriteI2C(LCD, LCD_RETURNHOME,CLCD_COMMAND);
	}
	void CLCD_I2C_SetCursor(CLCD_I2C_Name* LCD, uint8_t Xpos, uint8_t Ypos)
	{
		uint8_t DRAM_ADDRESS = 0x00;
		if(Xpos >= LCD->COLUMS)
		{
			Xpos = LCD->COLUMS - 1;
		}
		if(Ypos >= LCD->ROWS)
		{
			Ypos = LCD->ROWS -1;
		}
		if(Ypos == 0)
		{
			DRAM_ADDRESS = 0x00 + Xpos;
		}
		else if(Ypos == 1)
		{
			DRAM_ADDRESS = 0x40 + Xpos;
		}
		else if(Ypos == 2)
		{
			DRAM_ADDRESS = 0x14 + Xpos;
		}
		else if(Ypos == 3)
		{
			DRAM_ADDRESS = 0x54 + Xpos;
		}
		CLCD_WriteI2C(LCD, LCD_SETDDRAMADDR|DRAM_ADDRESS, CLCD_COMMAND);
	}
	void CLCD_I2C_WriteChar(CLCD_I2C_Name* LCD, char character)
	{
		CLCD_WriteI2C(LCD, character, CLCD_DATA);
	}
	void CLCD_I2C_WriteString(CLCD_I2C_Name* LCD, char *String)
	{
		while(*String)CLCD_I2C_WriteChar(LCD, *String++);
	}
	void CLCD_I2C_Clear(CLCD_I2C_Name* LCD)
	{
		CLCD_WriteI2C(LCD, LCD_CLEARDISPLAY, CLCD_COMMAND);
		CLCD_Delay(5);
	}
	void CLCD_I2C_ReturnHome(CLCD_I2C_Name* LCD)
	{
		CLCD_WriteI2C(LCD, LCD_RETURNHOME, CLCD_COMMAND);
		CLCD_Delay(5);
	}
	void CLCD_I2C_CursorOn(CLCD_I2C_Name* LCD)
	{
		LCD->DISPLAYCTRL |= LCD_CURSORON;
		CLCD_WriteI2C(LCD, LCD->DISPLAYCTRL, CLCD_COMMAND);
	}
	void CLCD_I2C_CursorOff(CLCD_I2C_Name* LCD)
	{
		LCD->DISPLAYCTRL &= ~LCD_CURSORON;
		CLCD_WriteI2C(LCD, LCD->DISPLAYCTRL, CLCD_COMMAND);
	}
	void CLCD_I2C_BlinkOn(CLCD_I2C_Name* LCD)
	{
		LCD->DISPLAYCTRL |= LCD_BLINKON;
		CLCD_WriteI2C(LCD, LCD->DISPLAYCTRL, CLCD_COMMAND);
	}
	void CLCD_I2C_BlinkOff(CLCD_I2C_Name* LCD)
	{
		LCD->DISPLAYCTRL &= ~LCD_BLINKON;
		CLCD_WriteI2C(LCD, LCD->DISPLAYCTRL, CLCD_COMMAND);
	}
