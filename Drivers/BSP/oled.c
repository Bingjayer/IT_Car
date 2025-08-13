#include "oled.h"
#include "oled_font.h"
#include "i2c.h"

extern const uint8_t F6x8[][6]; // 6x8ASCII字符集点阵
extern const uint8_t F8x16[];	// 8x16ASCII字符集点阵
extern const uint8_t Hzk[][32]; // 16x16汉字字符集点阵

/**********************************************************
 * OLED初始化命令
 ***********************************************************/
uint8_t CMD_Data[] = {
	0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0xA1, 0xC8, 0xDA,

	0x12, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0x8D, 0x14,

	0xAF};

/**
 * @function: void OLED_Init(void)
 * @description: OLED初始化
 * @return {*}
 */
void OLED_Init(void)
{
	HAL_Delay(200);

	uint8_t i = 0;
	for (i = 0; i < 23; i++)
	{
		OLED_WR_CMD(CMD_Data[i]);
	}
}

/**
 * @function: void OLED_WR_CMD(uint8_t cmd)
 * @description: 向设备写入命令
 * @param {uint8_t} cmd 命令字
 * @return {*}
 */
void OLED_WR_CMD(uint8_t cmd)
{
	HAL_I2C_Mem_Write(&hi2c1, 0x78, 0x00, I2C_MEMADD_SIZE_8BIT, &cmd, 1, 0x100);
}

/**
 * @function: void OLED_WR_DATA(uint8_t data)
 * @description: 向设备写入数据
 * @param {uint8_t} data 数据字
 * @return {*}
 */
void OLED_WR_DATA(uint8_t data)
{
	HAL_I2C_Mem_Write(&hi2c1, 0x78, 0x40, I2C_MEMADD_SIZE_8BIT, &data, 1, 0x100);
}

/**
 * @function: void OLED_On(void)
 * @description: 打开显示

 * @return {*}
 */
void OLED_On(void)
{
	uint8_t i, n;
	for (i = 0; i < 8; i++)
	{
		OLED_WR_CMD(0xb0 + i); // 设置页地址0~7
		OLED_WR_CMD(0x00);	   // 设置列地址低4位
		OLED_WR_CMD(0x10);	   // 设置列地址高4位
		for (n = 0; n < 128; n++)
			OLED_WR_DATA(1);
	}
}

/**
 * @function: OLED_Clear(void)
 * @description: 清屏,将整个显示屏清空!并不会有任何!!!
 * @return {*}
 */
void OLED_Clear(void)
{
	uint8_t i, n;
	for (i = 0; i < 8; i++)
	{
		OLED_WR_CMD(0xb0 + i); // 设置页地址0~7
		OLED_WR_CMD(0x00);	   // 设置列地址低4位
		OLED_WR_CMD(0x10);	   // 设置列地址高4位
		for (n = 0; n < 128; n++)
			OLED_WR_DATA(0);
	}
}

/**
 * @function: void OLED_Display_On(void)
 * @description: 打开OLED显示
 * @return {*}
 */
void OLED_Display_On(void)
{
	OLED_WR_CMD(0X8D); // SET DCDC ON
	OLED_WR_CMD(0X14); // DCDC ON
	OLED_WR_CMD(0XAF); // DISPLAY ON, 解除显示
}

/**
 * @function: void OLED_Display_Off(void)
 * @description: 关闭OLED显示
 * @return {*}
 */
void OLED_Display_Off(void)
{
	OLED_WR_CMD(0X8D); // SET DCDC OFF
	OLED_WR_CMD(0X10); // DCDC OFF
	OLED_WR_CMD(0XAE); // DISPLAY OFF, 关闭显示
}

/**
 * @function: void OLED_Set_Pos(uint8_t x, uint8_t y)
 * @description: 设置光标位置
 * @param {uint8_t} x,y
 * @return {*}
 */
void OLED_Set_Pos(uint8_t x, uint8_t y)
{
	OLED_WR_CMD(0xb0 + y);				   // 设置页地址0~7
	OLED_WR_CMD(((x & 0xf0) >> 4) | 0x10); // 设置列地址高4位
	OLED_WR_CMD(x & 0x0f);				   // 设置列地址低4位
}

/**
 * @function: unsigned int oled_pow(uint8_t m,uint8_t n)
 * @description: m^n
 * @param {uint8_t} m,n
 * @return {unsigned int} result
 */
unsigned int oled_pow(uint8_t m, uint8_t n)
{
	unsigned int result = 1;
	while (n--)
		result *= m;
	return result;
}

/**
 * @function: void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t Char_Size,uint8_t Color_Turn)
 * @description: 在OLED12864指定位置显示一个字符
 * @param {uint8_t} x:字符显示起始横坐标
 * @param {uint8_t} y:字符显示起始纵坐标
 * @param {uint8_t} chr:要显示的字符
 * @param {uint8_t} Char_Size:要显示字符的大小,选择16/12
 * @param {uint8_t} Color_Turn:是否反色显示(1是,0否)
 * @return {*}
 */
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t Char_Size, uint8_t Color_Turn)
{
	unsigned char c = 0, i = 0;
	c = chr - ' '; // 获取字符在字库中的偏移值
	if (x > 128 - 1)
	{
		x = 0;
		y = y + 2;
	}
	if (Char_Size == 16)
	{
		OLED_Set_Pos(x, y);
		for (i = 0; i < 8; i++)
		{
			if (Color_Turn)
				OLED_WR_DATA(~F8x16[c * 16 + i]);
			else
				OLED_WR_DATA(F8x16[c * 16 + i]);
		}
		OLED_Set_Pos(x, y + 1);
		for (i = 0; i < 8; i++)
		{
			if (Color_Turn)
				OLED_WR_DATA(~F8x16[c * 16 + i + 8]);
			else
				OLED_WR_DATA(F8x16[c * 16 + i + 8]);
		}
	}
	else
	{
		OLED_Set_Pos(x, y);
		for (i = 0; i < 6; i++)
		{
			if (Color_Turn)
				OLED_WR_DATA(~F6x8[c][i]);
			else
				OLED_WR_DATA(F6x8[c][i]);
		}
	}
}

/**
 * @function: void OLED_ShowString(uint8_t x, uint8_t y, uint8_t *chr, uint8_t Char_Size, uint8_t Color_Turn)
 * @description: 在OLED12864指定位置显示一个字符串
 * @param {uint8_t} x:字符显示起始横坐标
 * @param {uint8_t} y:字符显示起始纵坐标
 * @param {uint8_t} *chr:要显示的字符串
 * @param {uint8_t} Char_Size:要显示字符的大小,选择16/12
 * @param {uint8_t} Color_Turn:是否反色显示(1是,0否)
 * @return {*}
 */
void OLED_ShowString(uint8_t x, uint8_t y, char *chr, uint8_t Char_Size, uint8_t Color_Turn)
{
	uint8_t j = 0;
	while (chr[j] != '\0')
	{
		OLED_ShowChar(x, y, chr[j], Char_Size, Color_Turn);
		if (Char_Size == 12) // 6X8字符显示时每个字符占6个像素
			x += 6;
		else // 8X16字符显示时每个字符占8个像素
			x += 8;

		if (x > 122 && Char_Size == 12) // TextSize6x8超过一行显示时,换行
		{
			x = 0;
			y++;
		}
		if (x > 120 && Char_Size == 16) // TextSize8x16超过一行显示时,换行
		{
			x = 0;
			y++;
		}
		j++;
	}
}

/**
 * @function: void OLED_ShowNum(uint8_t x,uint8_t y,unsigned int num,uint8_t len,uint8_t size2, uint8_t Color_Turn)
 * @description: 显示数字
 * @param {uint8_t} x:字符显示起始横坐标, x:0~126
 * @param {uint8_t} y:字符显示起始纵坐标, y:0~7,选择字符大小为16时需要加2,选择字符大小为12时需要加1
 * @param {unsigned int} num:要显示的数字
 * @param {uint8_t } len:要显示的数字的位数
 * @param {uint8_t} size2:要显示数字的大小选择 16/12, 16为8X16, 12为6x8
 * @param {uint8_t} Color_Turn:是否反色显示(1是,0否)
 * @return {*}
 */
void OLED_ShowNum(uint8_t x, uint8_t y, unsigned int num, uint8_t len, uint8_t size2, uint8_t Color_Turn)
{
	uint8_t t, temp;
	uint8_t enshow = 0;
	for (t = 0; t < len; t++)
	{
		temp = (num / oled_pow(10, len - t - 1)) % 10;
		if (enshow == 0 && t < (len - 1))
		{
			if (temp == 0)
			{
				OLED_ShowChar(x + (size2 / 2) * t, y, ' ', size2, Color_Turn);
				continue;
			}
			else
				enshow = 1;
		}
		OLED_ShowChar(x + (size2 / 2) * t, y, temp + '0', size2, Color_Turn);
	}
}

/**
 * @function: void OLED_Showdecimal(uint8_t x,uint8_t y,float num,uint8_t z_len,uint8_t f_len,uint8_t size2, uint8_t Color_Turn)
 * @description: 显示浮点数
 * @param {uint8_t} x:字符显示起始横坐标, x:0~126
 * @param {uint8_t} y:字符显示起始纵坐标, y:0~7,选择字符大小为16时需要加2,选择字符大小为12时需要加1
 * @param {float} num:要显示的浮点数
 * @param {uint8_t } z_len:整数部分的位数
 * @param {uint8_t } f_len: 小数部分的位数
 * @param {uint8_t} size2:要显示数字的大小选择 16/12, 16为8X16, 12为6x8
 * @param {uint8_t} Color_Turn:是否反色显示(1是,0否)
 * @return {*}
 */
void OLED_Showdecimal(uint8_t x, uint8_t y, float num, uint8_t z_len, uint8_t f_len, uint8_t size2, uint8_t Color_Turn)
{
	uint8_t t, temp, i = 0; // i为负号标志位
	uint8_t enshow;
	int z_temp, f_temp;
	if (num < 0)
	{
		z_len += 1;
		i = 1;
		num = -num;
	}
	z_temp = (int)num;
	// 整数部分
	for (t = 0; t < z_len; t++)
	{
		temp = (z_temp / oled_pow(10, z_len - t - 1)) % 10;
		if (enshow == 0 && t < (z_len - 1))
		{
			if (temp == 0)
			{
				OLED_ShowChar(x + (size2 / 2) * t, y, ' ', size2, Color_Turn);
				continue;
			}
			else
				enshow = 1;
		}
		OLED_ShowChar(x + (size2 / 2) * t, y, temp + '0', size2, Color_Turn);
	}
	// 小数点
	OLED_ShowChar(x + (size2 / 2) * (z_len), y, '.', size2, Color_Turn);

	f_temp = (int)((num - z_temp) * (oled_pow(10, f_len)));
	// 小数部分
	for (t = 0; t < f_len; t++)
	{
		temp = (f_temp / oled_pow(10, f_len - t - 1)) % 10;
		OLED_ShowChar(x + (size2 / 2) * (t + z_len) + 5, y, temp + '0', size2, Color_Turn);
	}
	if (i == 1) // 如果是负数则在最前面加上一个负号
	{
		OLED_ShowChar(x, y, '-', size2, Color_Turn);
		i = 0;
	}
}

/**
 * @function: void OLED_ShowCHinese(uint8_t x,uint8_t y,uint8_t no, uint8_t Color_Turn)
 * @description: 在OLED指定位置显示16X16汉字
 * @param {uint8_t} x:汉字显示起始横坐标x: 0-112
 * @param {uint8_t} y:汉字显示起始纵坐标y: 0-6
 * @param {uint8_t} no:要显示汉字的编号
 * @param {uint8_t} Color_Turn:是否反色显示(1是,0否)
 * @return {*}
 */
void OLED_ShowCHinese(uint8_t x, uint8_t y, uint8_t no, uint8_t Color_Turn)
{
	uint8_t t = 0;
	OLED_Set_Pos(x, y);
	for (t = 0; t < 16; t++)
	{
		if (Color_Turn)
			OLED_WR_DATA(~Hzk[2 * no][t]); // 显示汉字的反色
		else
			OLED_WR_DATA(Hzk[2 * no][t]); // 显示汉字的正常颜色
	}

	OLED_Set_Pos(x, y + 1);
	for (t = 0; t < 16; t++)
	{
		if (Color_Turn)
			OLED_WR_DATA(~Hzk[2 * no + 1][t]); // 显示汉字的反色
		else
			OLED_WR_DATA(Hzk[2 * no + 1][t]); // 显示汉字的正常颜色
	}
}

/**
 * @function: void OLED_DrawBMP(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, uint8_t *  BMP,uint8_t Color_Turn)
 * @description: 在OLED指定位置显示BMP图像
 * @param {uint8_t} x0:图像起始显示横坐标  x0:0~127
 * @param {uint8_t} y0:图像起始显示纵坐标  y0:0~7
 * @param {uint8_t} x1:图像结束显示横坐标  x1:1~128
 * @param {uint8_t} y1:图像结束显示纵坐标  y1:1~8
 * @param {uint8_t} *BMP:指向要显示的BMP图像数据
 * @param {uint8_t} Color_Turn:是否反色显示(1是,0否)
 * @return {*}
 */
void OLED_DrawBMP(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, uint8_t *BMP, uint8_t Color_Turn)
{
	uint32_t j = 0;
	uint8_t x = 0, y = 0;

	if (y1 % 8 == 0)
		y = y1 / 8;
	else
		y = y1 / 8 + 1;
	for (y = y0; y < y1; y++)
	{
		OLED_Set_Pos(x0, y);
		for (x = x0; x < x1; x++)
		{
			if (Color_Turn)
				OLED_WR_DATA(~BMP[j++]); // 显示BMP图像的反色
			else
				OLED_WR_DATA(BMP[j++]); // 显示BMP图像的正常颜色
		}
	}
}

/**
 * @function: void OLED_HorizontalShift(uint8_t direction)
 * @description: 屏幕内容水平全屏滚动播放
 * @param {uint8_t} direction			LEFT	   0x27     	RIGHT  0x26
 * @return {*}
 */
void OLED_HorizontalShift(uint8_t direction)

{
	OLED_WR_CMD(0x2e);		// 停止滚动
	OLED_WR_CMD(direction); // 设置滚动方向
	OLED_WR_CMD(0x00);		// 虚拟字节设置，默认为0x00
	OLED_WR_CMD(0x00);		// 设置开始页地址
	OLED_WR_CMD(0x07);		// 设置每个滚动步骤之间的时间间隔的帧频
	//  0x00-5帧， 0x01-64帧， 0x02-128帧， 0x03-256帧， 0x04-3帧， 0x05-4帧， 0x06-25帧， 0x07-2帧，
	OLED_WR_CMD(0x07); // 设置结束页地址
	OLED_WR_CMD(0x00); // 虚拟字节设置，默认为0x00
	OLED_WR_CMD(0xff); // 虚拟字节设置，默认为0xff
	OLED_WR_CMD(0x2f); // 开启滚动-0x2f，禁用滚动-0x2e，禁用需要重写数据
}

/**
 * @function: void OLED_Some_HorizontalShift(uint8_t direction,uint8_t start,uint8_t end)
 * @description: 屏幕部分内容水平滚动播放
 * @param {uint8_t} direction			LEFT	   0x27     	RIGHT  0x26
 * @param {uint8_t} start 开始页地址  0x00~0x07
 * @param {uint8_t} end  结束页地址  0x01~0x07
 * @return {*}
 */
void OLED_Some_HorizontalShift(uint8_t direction, uint8_t start, uint8_t end)
{
	OLED_WR_CMD(0x2e);		// 停止滚动
	OLED_WR_CMD(direction); // 设置滚动方向
	OLED_WR_CMD(0x00);		// 虚拟字节设置，默认为0x00
	OLED_WR_CMD(start);		// 设置开始页地址
	OLED_WR_CMD(0x07);		// 设置每个滚动步骤之间的时间间隔的帧频,0x07即滚动速度2帧
	OLED_WR_CMD(end);		// 设置结束页地址
	OLED_WR_CMD(0x00);		// 虚拟字节设置，默认为0x00
	OLED_WR_CMD(0xff);		// 虚拟字节设置，默认为0xff
	OLED_WR_CMD(0x2f);		// 开启滚动-0x2f，禁用滚动-0x2e，禁用需要重写数据
}

/**
 * @function: void OLED_VerticalAndHorizontalShift(uint8_t direction)
 * @description: 屏幕内容垂直水平全屏滚动播放
 * @param {uint8_t} direction				右上滚动	 0x29
 *                                                            左上滚动   0x2A
 * @return {*}
 */
void OLED_VerticalAndHorizontalShift(uint8_t direction)
{
	OLED_WR_CMD(0x2e);		// 停止滚动
	OLED_WR_CMD(direction); // 设置滚动方向
	OLED_WR_CMD(0x01);		// 虚拟字节设置
	OLED_WR_CMD(0x00);		// 设置开始页地址
	OLED_WR_CMD(0x07);		// 设置每个滚动步骤之间的时间间隔的帧频，即滚动速度
	OLED_WR_CMD(0x07);		// 设置结束页地址
	OLED_WR_CMD(0x01);		// 垂直滚动偏移量
	OLED_WR_CMD(0x00);		// 虚拟字节设置，默认为0x00
	OLED_WR_CMD(0xff);		// 虚拟字节设置，默认为0xff
	OLED_WR_CMD(0x2f);		// 开启滚动-0x2f，禁用滚动-0x2e，禁用需要重写数据
}

/**
 * @function: void OLED_DisplayMode(uint8_t mode)
 * @description: 屏幕内容取反显示
 * @param {uint8_t} direction			ON	0xA7  ，
 *                                                          OFF	0xA6	默认此模式，设置像素点亮
 * @return {*}
 */
void OLED_DisplayMode(uint8_t mode)
{
	OLED_WR_CMD(mode);
}

/**
 * @function: void OLED_IntensityControl(uint8_t intensity)
 * @description: 屏幕亮度调节
 * @param  {uint8_t} intensity	0x00~0xFF,RESET=0x7F
 * @return {*}
 */
void OLED_IntensityControl(uint8_t intensity)
{
	OLED_WR_CMD(0x81);
	OLED_WR_CMD(intensity);
}
