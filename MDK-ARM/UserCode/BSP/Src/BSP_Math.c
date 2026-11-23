// 个人文件
#include "BSP_Math.h"
// 提供文件
#include "cmsis_os2.h"
#include "stdlib.h"

/*
Author: ZQH
内容：
--------- CRC 校验 ---------
1. CRC16_CCITT_Table()	CRC16_CCITT 查表法校验
2. crc16_ccitt()		CRC16_CCITT 逐位运算
3. CRC16_CCITT_FALSE()	CRC16_CCITT_FALSE 逐位运算
4. CRC16_MODBUS_Table()	CRC16_MODBUS 查表法校验
5. crc16_modbus()		CRC16_MODBUS 逐位运算
6. CRC16_SUM()			CRC16 累加和校验

--------- 取帧工具 ---------
7. GetBits()			从帧中取位

--------- 计次与统计 ---------
8. CNT()				计次并返回是否达到计数值
9. Stats_Update()		递推更新统计量
10. Stats_Var()			在线计算方差
11. Stats_VarOf()		计算离线数据方差

--------- 基础数学工具 ---------
12. Wrap_pi_deg()		角度归一化到[-180, 180]度
13. Wrap_pi_rad()		角度归一化到[-π, π]弧度
14. Linear_to_RRM()		线速度转电机转速
15. Cal_AccDec_Time()	计算加减速时间
16. Saturate()			数组比例限幅
17. sign()				符号函数
18. sat()				饱和函数

--------- 2D 矩阵与向量 ---------
19. mat2_identity()		单位阵
20. mat2_zero()			零阵
21. mat2_from_array()	从数组构造（行优先）
22. R2()				二维旋转矩阵
23. mat2_mul()			矩阵乘法
24. mat2_mul_vec()		矩阵乘向量
25. mat2_trans()		矩阵转置
26. mat2_add()			矩阵加法
27. mat2_sub()			矩阵减法
28. mat2_scale()		矩阵数乘
29. mat2_det()			矩阵行列式
30. mat2_inverse()		矩阵求逆
31. vec2_add()			向量加法
32. vec2_sub()			向量减法
33. vec2_scale()		向量数乘
34. vec2_dot()			向量点积
35. vec2_norm()			向量模长
36. vec2_normalize()		向量归一化

--------- 3D 矩阵与向量 ---------
37. mat3_identity()		单位阵
38. mat3_zero()			零阵
39. mat3_from_array()	从数组构造（行优先）
40. Rx()				绕 x 轴旋转
41. Ry()				绕 y 轴旋转
42. Rz()				绕 z 轴旋转
43. eulerToMatrix()		欧拉角转旋转矩阵
44. matrixToEuler()		旋转矩阵转欧拉角
45. mat3_mul()			矩阵乘法
46. mat3_mul_vec()		矩阵乘向量
47. mat3_trans()		矩阵转置
48. mat3_add()			矩阵加法
49. mat3_sub()			矩阵减法
50. mat3_scale()		矩阵数乘
51. mat3_det()			矩阵行列式
52. mat3_inverse()		矩阵求逆
53. vec3_add()			向量加法
54. vec3_sub()			向量减法
55. vec3_scale()		向量数乘
56. vec3_dot()			向量点积
57. vec3_cross()			向量叉积
58. vec3_norm()			向量模长
59. vec3_normalize()		向量归一化
*/

/* =============================== CRC 校验 =============================== */

/**
 * @brief CRC8_MAXIM 校验
 * @param data 数据缓冲区
 * @param length 数据长度
 * @return CRC8_MAXIM 校验码
 */
uint8_t const crc8_dji_table[256] = {
	0x00, 0x5E, 0xBC, 0xE2, 0x61, 0x3F, 0xDD, 0x83,
	0xC2, 0x9C, 0x7E, 0x20, 0xA3, 0xFD, 0x1F, 0x41,
	0x9D, 0xC3, 0x21, 0x7F, 0xFC, 0xA2, 0x40, 0x1E,
	0x5F, 0x01, 0xE3, 0xBD, 0x3E, 0x60, 0x82, 0xDC,
	0x23, 0x7D, 0x9F, 0xC1, 0x42, 0x1C, 0xFE, 0xA0,
	0xE1, 0xBF, 0x5D, 0x03, 0x80, 0xDE, 0x3C, 0x62,
	0xBE, 0xE0, 0x02, 0x5C, 0xDF, 0x81, 0x63, 0x3D,
	0x7C, 0x22, 0xC0, 0x9E, 0x1D, 0x43, 0xA1, 0xFF,
	0x46, 0x18, 0xFA, 0xA4, 0x27, 0x79, 0x9B, 0xC5,
	0x84, 0xDA, 0x38, 0x66, 0xE5, 0xBB, 0x59, 0x07,
	0xDB, 0x85, 0x67, 0x39, 0xBA, 0xE4, 0x06, 0x58,
	0x19, 0x47, 0xA5, 0xFB, 0x78, 0x26, 0xC4, 0x9A,
	0x65, 0x3B, 0xD9, 0x87, 0x04, 0x5A, 0xB8, 0xE6,
	0xA7, 0xF9, 0x1B, 0x45, 0xC6, 0x98, 0x7A, 0x24,
	0xF8, 0xA6, 0x44, 0x1A, 0x99, 0xC7, 0x25, 0x7B,
	0x3A, 0x64, 0x86, 0xD8, 0x5B, 0x05, 0xE7, 0xB9,
	0x8C, 0xD2, 0x30, 0x6E, 0xED, 0xB3, 0x51, 0x0F,
	0x4E, 0x10, 0xF2, 0xAC, 0x2F, 0x71, 0x93, 0xCD,
	0x11, 0x4F, 0xAD, 0xF3, 0x70, 0x2E, 0xCC, 0x92,
	0xD3, 0x8D, 0x6F, 0x31, 0xB2, 0xEC, 0x0E, 0x50,
	0xAF, 0xF1, 0x13, 0x4D, 0xCE, 0x90, 0x72, 0x2C,
	0x6D, 0x33, 0xD1, 0x8F, 0x0C, 0x52, 0xB0, 0xEE,
	0x32, 0x6C, 0x8E, 0xD0, 0x53, 0x0D, 0xEF, 0xB1,
	0xF0, 0xAE, 0x4C, 0x12, 0x91, 0xCF, 0x2D, 0x73,
	0xCA, 0x94, 0x76, 0x28, 0xAB, 0xF5, 0x17, 0x49,
	0x08, 0x56, 0xB4, 0xEA, 0x69, 0x37, 0xD5, 0x8B,
	0x57, 0x09, 0xEB, 0xB5, 0x36, 0x68, 0x8A, 0xD4,
	0x95, 0xCB, 0x29, 0x77, 0xF4, 0xAA, 0x48, 0x16,
	0xE9, 0xB7, 0x55, 0x0B, 0x88, 0xD6, 0x34, 0x6A,
	0x2B, 0x75, 0x97, 0xC9, 0x4A, 0x14, 0xF6, 0xA8,
	0x74, 0x2A, 0xC8, 0x96, 0x15, 0x4B, 0xA9, 0xF7,
	0xB6, 0xE8, 0x0A, 0x54, 0xD7, 0x89, 0x6B, 0x35};
uint8_t CRC8_DJI_Table(const uint8_t *data, uint32_t length)
{
	uint8_t crc = 0xFFU;
	uint32_t i;
	if (data == NULL)
		return crc;
	for (i = 0U; i < length; i++)
		crc = crc8_dji_table[crc ^ data[i]];
	return crc;
}
uint8_t CRC8_DJI(const uint8_t *data, uint32_t length)
{
	uint8_t crc = 0xFFU;
	uint32_t i;
	uint8_t bit;
	if (data == NULL)
		return crc;
	for (i = 0U; i < length; i++)
	{
		crc ^= data[i];
		for (bit = 0U; bit < 8U; bit++)
		{
			if ((crc & 0x01U) != 0U)
				crc = (uint8_t)((crc >> 1U) ^ 0x8CU);
			else
				crc = (uint8_t)(crc >> 1U);
		}
	}
	return crc;
}

/**
 * @brief CRC16_CCITT 校验
 * @param data 数据缓冲区
 * @param length 数据长度
 * @return CRC16 校验码
 */
uint16_t const crc16_ccitt_table[256] = {
	0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf,
	0x8c48, 0x9dc1, 0xaf5a, 0xbed3, 0xca6c, 0xdbe5, 0xe97e, 0xf8f7,
	0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
	0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876,
	0x2102, 0x308b, 0x0210, 0x1399, 0x6726, 0x76af, 0x4434, 0x55bd,
	0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
	0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c,
	0xbdcb, 0xac42, 0x9ed9, 0x8f50, 0xfbef, 0xea66, 0xd8fd, 0xc974,
	0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
	0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3,
	0x5285, 0x430c, 0x7197, 0x601e, 0x14a1, 0x0528, 0x37b3, 0x263a,
	0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
	0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9,
	0xef4e, 0xfec7, 0xcc5c, 0xddd5, 0xa96a, 0xb8e3, 0x8a78, 0x9bf1,
	0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
	0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70,
	0x8408, 0x9581, 0xa71a, 0xb693, 0xc22c, 0xd3a5, 0xe13e, 0xf0b7,
	0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
	0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036,
	0x18c1, 0x0948, 0x3bd3, 0x2a5a, 0x5ee5, 0x4f6c, 0x7df7, 0x6c7e,
	0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
	0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd,
	0xb58b, 0xa402, 0x9699, 0x8710, 0xf3af, 0xe226, 0xd0bd, 0xc134,
	0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
	0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3,
	0x4a44, 0x5bcd, 0x6956, 0x78df, 0x0c60, 0x1de9, 0x2f72, 0x3efb,
	0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
	0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a,
	0xe70e, 0xf687, 0xc41c, 0xd595, 0xa12a, 0xb0a3, 0x8238, 0x93b1,
	0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
	0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330,
	0x7bc7, 0x6a4e, 0x58d5, 0x495c, 0x3de3, 0x2c6a, 0x1ef1, 0x0f78};
uint16_t CRC16_CCITT_Table(const uint8_t *data, uint32_t length) // 查表法
{
	uint16_t crc = 0x0000; // 初始值
	uint32_t i;
	if (length == 0)
		return 0;
	for (i = 0; i < length; i++)
		crc = (crc >> 8) ^ crc16_ccitt_table[(crc ^ data[i]) & 0xff];
	return crc;
}
uint16_t crc16_ccitt(const uint8_t *data, size_t length)
{
	uint16_t crc = 0X0000; // 初始值
	for (size_t i = 0; i < length; i++)
	{
		crc ^= data[i];
		for (int j = 0; j < 8; j++)
		{
			if (crc & 0x0001)
				crc = (crc >> 1) ^ 0x8408;
			else
				crc = crc >> 1;
		}
	}
	return crc;
}
uint16_t CRC16_DJI_Table(const uint8_t *data, uint32_t length)
{
	uint16_t crc = 0xFFFFU;
	uint32_t i;
	if (data == NULL)
		return crc;
	for (i = 0U; i < length; i++)
		crc = (uint16_t)((crc >> 8U) ^ crc16_ccitt_table[(crc ^ data[i]) & 0xFFU]);
	return crc;
}
uint16_t crc16_DJI_ccitt(const uint8_t *data, size_t length)
{
	uint16_t crc = 0XFFFFU; // 初始值
	for (size_t i = 0; i < length; i++)
	{
		crc ^= data[i];
		for (int j = 0; j < 8; j++)
		{
			if (crc & 0x0001)
				crc = (crc >> 1) ^ 0x8408;
			else
				crc = crc >> 1;
		}
	}
	return crc;
}
/**
 * @brief CRC16_CCITT_FALSE 校验
 * @param data 数据缓冲区
 * @param length 数据长度
 * @return CRC16 校验码
 */
uint16_t CRC16_CCITT_FALSE(const uint8_t *data, uint32_t length)
{
	uint16_t crc = 0xFFFFU;
	uint32_t i;
	uint8_t bit;

	for (i = 0U; i < length; ++i)
	{
		crc ^= (uint16_t)((uint16_t)data[i] << 8);
		for (bit = 0U; bit < 8U; ++bit)
		{
			if ((crc & 0x8000U) != 0U)
				crc = (uint16_t)((crc << 1) ^ 0x1021U);
			else
				crc = (uint16_t)(crc << 1);
		}
	}
	return crc;
}

/**
 * @brief CRC16_MODBUS 校验
 * @param data 数据缓冲区
 * @param length 数据长度
 * @return CRC16 校验码
 */
uint16_t const crc16_modbus_table[256] = {
	0x0000, 0xC0C1, 0xC181, 0x0140, 0xC301, 0x03C0, 0x0280, 0xC241,
	0xC601, 0x06C0, 0x0780, 0xC741, 0x0500, 0xC5C1, 0xC481, 0x0440,
	0xCC01, 0x0CC0, 0x0D80, 0xCD41, 0x0F00, 0xCFC1, 0xCE81, 0x0E40,
	0x0A00, 0xCAC1, 0xCB81, 0x0B40, 0xC901, 0x09C0, 0x0880, 0xC841,
	0xD801, 0x18C0, 0x1980, 0xD941, 0x1B00, 0xDBC1, 0xDA81, 0x1A40,
	0x1E00, 0xDEC1, 0xDF81, 0x1F40, 0xDD01, 0x1DC0, 0x1C80, 0xDC41,
	0x1400, 0xD4C1, 0xD581, 0x1540, 0xD701, 0x17C0, 0x1680, 0xD641,
	0xD201, 0x12C0, 0x1380, 0xD341, 0x1100, 0xD1C1, 0xD081, 0x1040,
	0xF001, 0x30C0, 0x3180, 0xF141, 0x3300, 0xF3C1, 0xF281, 0x3240,
	0x3600, 0xF6C1, 0xF781, 0x3740, 0xF501, 0x35C0, 0x3480, 0xF441,
	0x3C00, 0xFCC1, 0xFD81, 0x3D40, 0xFF01, 0x3FC0, 0x3E80, 0xFE41,
	0xFA01, 0x3AC0, 0x3B80, 0xFB41, 0x3900, 0xF9C1, 0xF881, 0x3840,
	0x2800, 0xE8C1, 0xE981, 0x2940, 0xEB01, 0x2BC0, 0x2A80, 0xEA41,
	0xEE01, 0x2EC0, 0x2F80, 0xEF41, 0x2D00, 0xEDC1, 0xEC81, 0x2C40,
	0xE401, 0x24C0, 0x2580, 0xE541, 0x2700, 0xE7C1, 0xE681, 0x2640,
	0x2200, 0xE2C1, 0xE381, 0x2340, 0xE101, 0x21C0, 0x2080, 0xE041,
	0xA001, 0x60C0, 0x6180, 0xA141, 0x6300, 0xA3C1, 0xA281, 0x6240,
	0x6600, 0xA6C1, 0xA781, 0x6740, 0xA501, 0x65C0, 0x6480, 0xA441,
	0x6C00, 0xACC1, 0xAD81, 0x6D40, 0xAF01, 0x6FC0, 0x6E80, 0xAE41,
	0xAA01, 0x6AC0, 0x6B80, 0xAB41, 0x6900, 0xA9C1, 0xA881, 0x6840,
	0x7800, 0xB8C1, 0xB981, 0x7940, 0xBB01, 0x7BC0, 0x7A80, 0xBA41,
	0xBE01, 0x7EC0, 0x7F80, 0xBF41, 0x7D00, 0xBDC1, 0xBC81, 0x7C40,
	0xB401, 0x74C0, 0x7580, 0xB541, 0x7700, 0xB7C1, 0xB681, 0x7640,
	0x7200, 0xB2C1, 0xB381, 0x7340, 0xB101, 0x71C0, 0x7080, 0xB041,
	0x5000, 0x90C1, 0x9181, 0x5140, 0x9301, 0x53C0, 0x5280, 0x9241,
	0x9601, 0x56C0, 0x5780, 0x9741, 0x5500, 0x95C1, 0x9481, 0x5440,
	0x9C01, 0x5CC0, 0x5D80, 0x9D41, 0x5F00, 0x9FC1, 0x9E81, 0x5E40,
	0x5A00, 0x9AC1, 0x9B81, 0x5B40, 0x9901, 0x59C0, 0x5880, 0x9841,
	0x8801, 0x48C0, 0x4980, 0x8941, 0x4B00, 0x8BC1, 0x8A81, 0x4A40,
	0x4E00, 0x8EC1, 0x8F81, 0x4F40, 0x8D01, 0x4DC0, 0x4C80, 0x8C41,
	0x4400, 0x84C1, 0x8581, 0x4540, 0x8701, 0x47C0, 0x4680, 0x8641,
	0x8201, 0x42C0, 0x4380, 0x8341, 0x4100, 0x81C1, 0x8081, 0x4040};
uint16_t CRC16_MODBUS_Table(const uint8_t *data, uint32_t length) // 查表法
{
	uint16_t crc = 0xFFFF; // 初始值
	uint32_t i;
	if (length == 0)
		return 0;
	for (i = 0; i < length; i++)
		crc = (crc >> 8) ^ crc16_modbus_table[(crc ^ data[i]) & 0xFF];
	return crc;
}
uint16_t crc16_modbus(const uint8_t *data, size_t length) // 逐位运算
{
	uint16_t crc = 0xFFFF;
	for (size_t i = 0; i < length; i++)
	{
		crc ^= data[i];
		for (int j = 0; j < 8; j++)
		{
			if (crc & 0x0001)
				crc = (crc >> 1) ^ 0xA001; // 0x8005 的反射形式
			else
				crc = crc >> 1;
		}
	}
	return crc;
}

/**
 * @brief CRC16_SUM 校验和
 * @param data 数据缓冲区
 * @param length 数据长度
 * @return CRC16 校验码
 */
uint16_t CRC16_SUM(const uint8_t *data, uint32_t length)
{
	uint16_t sum = 0X0000;
	for (uint32_t i = 0; i < length; i++)
	{
		sum += data[i];
	}
	return sum;
}

/* =============================== 取帧工具 =============================== */
/**
 * @brief 按 LSB-first 从帧中取位
 * @param frame 完整帧
 * @param bit_off 起始位偏移
 * @param bit_len 位长度
 * @return 取出的无符号值
 */
uint32_t GetBits(const uint8_t *frame, uint16_t bit_off, uint8_t bit_len)
{
	uint32_t value = 0;
	if (frame == NULL || bit_len == 0 || bit_len > 32)
		return 0;
	for (uint8_t i = 0; i < bit_len; i++)
	{
		uint16_t total_bit_index = bit_off + i;
		uint16_t byte_index = total_bit_index / 8;
		uint8_t bit_index = total_bit_index % 8;
		uint8_t bit_value = (frame[byte_index] >> bit_index) & 0x01;
		value |= ((uint32_t)bit_value << i);
	}
	return value;
}

/* =============================== 计次工具 =============================== */

/**
 * @brief CNT不带延迟的计次操作
 * @param type_cnt 计数器指针
 * @param cnt 计数上限
 * @return 0表示计数未达到上限，1表示计数达到上限
 */
uint8_t CNT(Math_Cnt *type_cnt, uint8_t cnt)
{
	type_cnt->cur_cnt++;
	if (type_cnt->cur_cnt % cnt == 0)
	{
		return 1;
	}
	return 0;
}

/* =============================== 递推统计 =============================== */

/**
 * @brief 递推更新统计量
 * @param s 统计量结构体指针
 * @param x 新样本值
 * @param is_new 是否为新样本，true表示新样本，false表示重复样本
 */
void Stats_Update(Stats *s, float x, bool is_new)
{
	if (is_new)
	{
		if (!isfinite(x))
			return;
		s->count++;
		float delta = x - s->mean;
		s->mean += delta / (float)s->count;
		s->m2 += delta * (x - s->mean);
		if (s->count >= 2)
			s->variance = s->m2 / (float)(s->count - 1);
	}
}

/**
 * @brief 计算方差
 * @param s 统计量结构体指针
 */
float Stats_Var(Stats *s)
{
	if (s->count >= 2)
		s->variance = s->m2 / (float)(s->count - 1);
	else
		s->variance = 0.0f;
	return s->variance;
}

/**
 * @brief 计算数据数组的方差
 * @param data 数据数组指针
 * @param len 数据长度
 * @param mean 平均值指针，用于返回计算得到的平均值
 * @return 方差值
 */
float Stats_VarOf(const float *data, uint32_t n, float *mean)
{
	Stats s = {0};
	uint32_t i;

	if (data != NULL)
		for (i = 0; i < n; i++)
			Stats_Update(&s, data[i], true);
	if (mean != NULL)
		*mean = s.mean;
	return Stats_Var(&s);
}
/* =============================== 角度工具 =============================== */

/**
 * @brief 计算最小角度差
 * @param tar_angle 目标角度
 * @param cur_angle 当前角度
 * @return 最小角度差，范围在[-180, 180]之间
 */
float Wrap_pi_deg(float angle)
{
	if (!isfinite(angle))
		return 0.0f;
	while (angle > 180.0f)
		angle -= 360.0f;
	while (angle < -180.0f)
		angle += 360.0f;
	return angle;
}

/**
 * @brief 将角度归一化到 (-π, π] 范围内
 * @param angle 输入角度
 * @return 归一化后的弧度
 */
float Wrap_pi_rad(float angle)
{
	if (!isfinite(angle))
		return 0.0f;
	while (angle > M_PI)
		angle -= 2.0f * M_PI;
	while (angle <= -M_PI)
		angle += 2.0f * M_PI;
	return angle * DEG2RAD;
}

/* =============================== 线速度转电机转速 =============================== */

/**
 * @brief 将线速度转换为电机转速（RPM）
 * @param linear_spd 线速度（单位：米/秒）
 * @param wheel_radius 轮子半径（单位：米）
 * @return 电机转速（单位：RPM）
 */
float Linear_to_RRM(float linear_spd, float wheel_radius)
{
	if (wheel_radius <= 0.0f)
		return 0.0f; // 避免除以零
	return linear_spd * 60.0f / (2.0f * M_PI * wheel_radius);
}

/* =============================== 加减速计算 =============================== */

/**
 * @brief 计算加减速时间
 * @param total_distance 总距离
 * @param max_a 最大加速度
 * @param max_v 最大速度
 * @return 加减速时间
 */
float Cal_AccDec_Time(float total_dist, float max_a, float max_v)
{
	// 避免除以零或负加速度
	if (max_a <= 0.0f || max_v <= 0.0f || total_dist <= 0.0f)
		return 0.0f;

	// 计算加速和减速所需的距离
	float acc_dist = (max_v * max_v) / (2.0f * max_a);
	// 若能够达到最大速度
	if (total_dist >= 2.0f * acc_dist)
	{
		float cruise_dist = total_dist - 2.0f * acc_dist;
		return 2.0f * (max_v / max_a) + (cruise_dist / max_v);
	}
	// 若不能达到最大速度，则重新计算加速度时间
	return 2.0f * sqrtf(total_dist / max_a);
}

/* =============================== 数学函数 =============================== */

/**
 * @brief 比例限幅函数
 * @param num 数据个数
 * @param Data 输入数据数组
 * @param limit 限幅值
 */
void Saturate(uint8_t num, float Data[], float limit)
{
	float max_value = 0.0f;
	for (int i = 0; i < num; i++)
	{
		if (fabsf(Data[i]) > max_value)
			max_value = fabsf(Data[i]);
	}
	float coeff = (max_value > limit) ? limit / max_value : 1.0f;
	for (int i = 0; i < num; i++)
	{
		Data[i] *= coeff;
	}
}
/**
 * @brief 计算符号函数
 * @param s 输入值
 * @return 1.0f表示正数，-1.0f表示负数，0.0f表示零
 */
float sign(float s)
{
	if (s > 0.0f)
		return 1.0f;
	else if (s < 0.0f)
		return -1.0f;
	else
		return 0.0f;
}

/**
 * @brief 饱和函数
 * @param s 输入值
 * @param phi 饱和值
 * @return 饱和后的值
 */
float sat(float s, float phi)
{
	if (s > phi)
		return 1.0f;
	else if (s < -phi)
		return -1.0f;
	else
		return s / phi;
}

/* =============================== 2D 矩阵计算 =============================== */

// ---------- 构造 ----------

/**
 * @brief 2D单位矩阵
 */
Mat2 mat2_identity(void)
{
	Mat2 R = {{{1, 0}, {0, 1}}};
	return R;
}

/**
 * @brief 2D零矩阵
 */
Mat2 mat2_zero(void)
{
	Mat2 R = {{{0, 0}, {0, 0}}};
	return R;
}

/**
 * @brief 从数组构造2D矩阵
 */
Mat2 mat2_from_array(const float arr[4])
{
	Mat2 R;
	for (int i = 0; i < 2; i++)
		for (int j = 0; j < 2; j++)
			R.m[i][j] = arr[i * 2 + j];
	return R;
}

// ---------- 基本旋转 ----------

/**
 * @brief 生成二维旋转矩阵
 * @param angle 旋转角度，单位为弧度
 */
Mat2 R2(float angle)
{
	Mat2 R;
	float c = cosf(angle * DEG2RAD), s = sinf(angle * DEG2RAD);
	R.m[0][0] = c;
	R.m[0][1] = -s;
	R.m[1][0] = s;
	R.m[1][1] = c;
	return R;
}

// ---------- 运算 ----------

/**
 * @brief 2D矩阵乘法
 */
Mat2 mat2_mul(Mat2 A, Mat2 B)
{
	Mat2 C;
	for (int i = 0; i < 2; i++)
		for (int j = 0; j < 2; j++)
			C.m[i][j] = A.m[i][0] * B.m[0][j] + A.m[i][1] * B.m[1][j];
	return C;
}

/**
 * @brief 2D矩阵乘向量
 */
Vec2 mat2_mul_vec(Mat2 A, Vec2 v)
{
	Vec2 r;
	r.x = A.m[0][0] * v.x + A.m[0][1] * v.y;
	r.y = A.m[1][0] * v.x + A.m[1][1] * v.y;
	return r;
}

/**
 * @brief 2D矩阵转置
 */
Mat2 mat2_trans(Mat2 A)
{
	Mat2 T;
	for (int i = 0; i < 2; i++)
		for (int j = 0; j < 2; j++)
			T.m[i][j] = A.m[j][i];
	return T;
}

/**
 * @brief 2D矩阵加法
 */
Mat2 mat2_add(Mat2 A, Mat2 B)
{
	Mat2 C;
	for (int i = 0; i < 2; i++)
		for (int j = 0; j < 2; j++)
			C.m[i][j] = A.m[i][j] + B.m[i][j];
	return C;
}

/**
 * @brief 2D矩阵减法
 */
Mat2 mat2_sub(Mat2 A, Mat2 B)
{
	Mat2 C;
	for (int i = 0; i < 2; i++)
		for (int j = 0; j < 2; j++)
			C.m[i][j] = A.m[i][j] - B.m[i][j];
	return C;
}

/**
 * @brief 2D矩阵数乘
 */
Mat2 mat2_scale(Mat2 A, float k)
{
	Mat2 C;
	for (int i = 0; i < 2; i++)
		for (int j = 0; j < 2; j++)
			C.m[i][j] = A.m[i][j] * k;
	return C;
}

/**
 * @brief 2D矩阵行列式
 */
float mat2_det(Mat2 A)
{
	return A.m[0][0] * A.m[1][1] - A.m[0][1] * A.m[1][0];
}

/**
 * @brief 2D矩阵求逆
 * @details 奇异矩阵返回零矩阵
 */
Mat2 mat2_inverse(Mat2 A)
{
	float det = mat2_det(A);
	if (fabsf(det) < 1e-9f)
		return mat2_zero();

	Mat2 inv;
	inv.m[0][0] = A.m[1][1] / det;
	inv.m[0][1] = -A.m[0][1] / det;
	inv.m[1][0] = -A.m[1][0] / det;
	inv.m[1][1] = A.m[0][0] / det;
	return inv;
}

// ---------- 向量 ----------

/**
 * @brief 2D向量加法
 */
Vec2 vec2_add(Vec2 a, Vec2 b)
{
	Vec2 r = {a.x + b.x, a.y + b.y};
	return r;
}

/**
 * @brief 2D向量减法
 */
Vec2 vec2_sub(Vec2 a, Vec2 b)
{
	Vec2 r = {a.x - b.x, a.y - b.y};
	return r;
}

/**
 * @brief 2D向量数乘
 */
Vec2 vec2_scale(Vec2 a, float k)
{
	Vec2 r = {a.x * k, a.y * k};
	return r;
}

/**
 * @brief 2D向量点积
 */
float vec2_dot(Vec2 a, Vec2 b)
{
	return a.x * b.x + a.y * b.y;
}

/**
 * @brief 2D向量模长
 */
float vec2_norm(Vec2 a)
{
	return sqrtf(a.x * a.x + a.y * a.y);
}

/**
 * @brief 2D向量归一化
 * @details 零向量保持不变
 */
Vec2 vec2_normalize(Vec2 a)
{
	float n = vec2_norm(a);
	if (n < 1e-9f)
		return a;
	return vec2_scale(a, 1.0f / n);
}

/* =============================== 3D 矩阵计算 =============================== */

// ---------- 构造 ----------

/**
 * @brief 单位矩阵
 * @return 单位矩阵
 */
Mat3 mat3_identity(void)
{
	Mat3 R = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
	return R;
}

/**
 * @brief 零矩阵
 * @return 零矩阵
 */
Mat3 mat3_zero(void)
{
	Mat3 R = {{{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}};
	return R;
}

/**
 * @brief 从数组构造矩阵
 * @param arr 输入数组
 * @return 构造的矩阵
 */
Mat3 mat3_from_array(const float arr[9])
{
	Mat3 R;
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++)
			R.m[i][j] = arr[i * 3 + j];
	return R;
}

// ============================================================
// 基本旋转
// ============================================================

/**
 * @brief 绕 x 轴旋转
 * @param phi 旋转角度
 * @return 旋转矩阵
 * @details Rx(phi)：绕 x 轴转 phi
 * @details [1   0      0   ]
 * @details [0  cosφ  -sinφ ]
 * @details [0  sinφ   cosφ ]
 */

Mat3 Rx(float phi)
{
	Mat3 R;
	float c = cosf(phi), s = sinf(phi);
	R.m[0][0] = 1;
	R.m[0][1] = 0;
	R.m[0][2] = 0;
	R.m[1][0] = 0;
	R.m[1][1] = c;
	R.m[1][2] = -s;
	R.m[2][0] = 0;
	R.m[2][1] = s;
	R.m[2][2] = c;
	return R;
}

/**
 * @brief 绕 y 轴旋转
 * @param theta 旋转角度
 * @return 旋转矩阵
 * @details Ry(theta)：绕 y 轴转 theta
 * @details [ cosθ  0  sinθ ]
 * @details [   0   1    0  ]
 * @details [-sinθ  0  cosθ ]
 */
Mat3 Ry(float theta)
{
	Mat3 R;
	float c = cosf(theta), s = sinf(theta);
	R.m[0][0] = c;
	R.m[0][1] = 0;
	R.m[0][2] = s;
	R.m[1][0] = 0;
	R.m[1][1] = 1;
	R.m[1][2] = 0;
	R.m[2][0] = -s;
	R.m[2][1] = 0;
	R.m[2][2] = c;
	return R;
}

/**
 * @brief 绕 z 轴旋转
 * @param psi 旋转角度
 * @return 旋转矩阵
 * @details Rz(psi)：绕 z 轴转 psi
 * @details [ cosψ  -sinψ  0 ]
 * @details [ sinψ   cosψ  0 ]
 * @details [   0      0   1 ]
 */
Mat3 Rz(float psi)
{
	Mat3 R;
	float c = cosf(psi), s = sinf(psi);
	R.m[0][0] = c;
	R.m[0][1] = -s;
	R.m[0][2] = 0;
	R.m[1][0] = s;
	R.m[1][1] = c;
	R.m[1][2] = 0;
	R.m[2][0] = 0;
	R.m[2][1] = 0;
	R.m[2][2] = 1;
	return R;
}

// ============================================================
// 欧拉角 <-> 旋转矩阵（ZYX）
// ============================================================

/**
 * @brief 欧拉角 -> 旋转矩阵
 * @param roll  roll角
 * @param pitch pitch角
 * @param yaw   yaw角
 * @return 旋转矩阵
 * @details R = Rz(yaw) * Ry(pitch) * Rx(roll)
 * @details 第三行用于算 K、L、W_meas：
 * @details   r31 = -sin(pitch)
 * @details   r32 =  cos(pitch)*sin(roll)
 * @details   r33 =  cos(pitch)*cos(roll)
 */
Mat3 eulerToMatrix(float roll_rad, float pitch_rad, float yaw_rad)
{
	Mat3 R;
	float cr = cosf(roll_rad), sr = sinf(roll_rad);
	float cp = cosf(pitch_rad), sp = sinf(pitch_rad);
	float cy = cosf(yaw_rad), sy = sinf(yaw_rad);

	R.m[0][0] = cy * cp;
	R.m[0][1] = cy * sp * sr - sy * cr;
	R.m[0][2] = cy * sp * cr + sy * sr;

	R.m[1][0] = sy * cp;
	R.m[1][1] = sy * sp * sr + cy * cr;
	R.m[1][2] = sy * sp * cr - cy * sr;

	R.m[2][0] = -sp;
	R.m[2][1] = cp * sr;
	R.m[2][2] = cp * cr;

	return R;
}

/**
 * @brief 旋转矩阵 -> 欧拉角
 * @param R 旋转矩阵
 * @param roll roll角
 * @param pitch pitch角
 * @param yaw yaw角
 * @details pitch = asin(-r20)
 * @details roll  = atan2(r21, r22)
 * @details yaw   = atan2(r10, r00)
 * @details 万向锁时 pitch = ±90°，roll 和 yaw 不唯一
 */
void matrixToEuler(Mat3 R, float *roll_deg, float *pitch_deg, float *yaw_deg)
{
	if(roll_deg==NULL||pitch_deg==NULL||yaw_deg==NULL) return;
	float sp = -R.m[2][0];
	if (sp > 1.0f)
		sp = 1.0f;
	if (sp < -1.0f)
		sp = -1.0f;
	*pitch_deg = asinf(sp) * RAD2DEG;

	if (fabsf(R.m[2][0]) > 0.9999f)
	{
		*roll_deg = 0.0f;
		*yaw_deg = atan2f(R.m[0][1], R.m[1][1]) * RAD2DEG;
	}
	else
	{
		*roll_deg = atan2f(R.m[2][1], R.m[2][2]) * RAD2DEG;
		*yaw_deg = atan2f(R.m[1][0], R.m[0][0]) * RAD2DEG;
	}
}

// ============================================================
// 矩阵运算
// ============================================================

/**
 * @brief 矩阵乘法
 * @param A 矩阵 A
 * @param B 矩阵 B
 * @return 矩阵 C = A * B
 * @details 物理意义：先 B 后 A
 */
Mat3 mat3_mul(Mat3 A, Mat3 B)
{
	Mat3 C;
	for (int i = 0; i < 3; i++)
	{
		for (int j = 0; j < 3; j++)
		{
			C.m[i][j] = A.m[i][0] * B.m[0][j] + A.m[i][1] * B.m[1][j] + A.m[i][2] * B.m[2][j];
		}
	}
	return C;
}

/**
 * @brief 矩阵乘向量
 * @param A 矩阵 A
 * @param v 向量 v
 * @return 向量 r = A * v
 * @details 物理意义：把向量 v 从 A 的坐标系转到世界坐标系
 */
Vec3 mat3_mul_vec(Mat3 A, Vec3 v)
{
	Vec3 r;
	r.x = A.m[0][0] * v.x + A.m[0][1] * v.y + A.m[0][2] * v.z;
	r.y = A.m[1][0] * v.x + A.m[1][1] * v.y + A.m[1][2] * v.z;
	r.z = A.m[2][0] * v.x + A.m[2][1] * v.y + A.m[2][2] * v.z;
	return r;
}

/**
 * @brief 矩阵转置
 * @param A 矩阵 A
 * @return 矩阵 A^T
 * @details 旋转矩阵：R^T = R^-1，撤销旋转用转置
 */
Mat3 mat3_trans(Mat3 A)
{
	Mat3 T;
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++)
			T.m[i][j] = A.m[j][i];
	return T;
}

/**
 * @brief 矩阵加法
 * @param A 矩阵 A
 * @param B 矩阵 B
 * @return 矩阵 C = A + B
 */
Mat3 mat3_add(Mat3 A, Mat3 B)
{
	Mat3 C;
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++)
			C.m[i][j] = A.m[i][j] + B.m[i][j];
	return C;
}

/**
 * @brief 矩阵减法
 * @param A 矩阵 A
 * @param B 矩阵 B
 * @return 矩阵 C = A - B
 */
Mat3 mat3_sub(Mat3 A, Mat3 B)
{
	Mat3 C;
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++)
			C.m[i][j] = A.m[i][j] - B.m[i][j];
	return C;
}

/**
 * @brief 矩阵数乘
 * @param A 矩阵 A
 * @param k 标量 k
 * @return 矩阵 C = A * k
 */
Mat3 mat3_scale(Mat3 A, float k)
{
	Mat3 C;
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++)
			C.m[i][j] = A.m[i][j] * k;
	return C;
}

/**
 * @brief 矩阵行列式
 * @param A 矩阵 A
 * @return 行列式 det(A)
 * @details 旋转矩阵 det = 1
 */
float mat3_det(Mat3 A)
{
	return A.m[0][0] * (A.m[1][1] * A.m[2][2] - A.m[1][2] * A.m[2][1]) - A.m[0][1] * (A.m[1][0] * A.m[2][2] - A.m[1][2] * A.m[2][0]) + A.m[0][2] * (A.m[1][0] * A.m[2][1] - A.m[1][1] * A.m[2][0]);
}

/**
 * @brief 矩阵求逆（伴随矩阵法）
 * @param A 矩阵 A
 * @return 矩阵 A^-1
 * @details 注意：旋转矩阵请用 mat3_transpose，比这个快 10 倍
 */
Mat3 mat3_inverse(Mat3 A)
{
	float det = mat3_det(A);
	if (fabsf(det) < 1e-9f)
	{
		return mat3_zero(); // 奇异矩阵
	}

	Mat3 inv;
	inv.m[0][0] = (A.m[1][1] * A.m[2][2] - A.m[1][2] * A.m[2][1]) / det;
	inv.m[0][1] = -(A.m[0][1] * A.m[2][2] - A.m[0][2] * A.m[2][1]) / det;
	inv.m[0][2] = (A.m[0][1] * A.m[1][2] - A.m[0][2] * A.m[1][1]) / det;

	inv.m[1][0] = -(A.m[1][0] * A.m[2][2] - A.m[1][2] * A.m[2][0]) / det;
	inv.m[1][1] = (A.m[0][0] * A.m[2][2] - A.m[0][2] * A.m[2][0]) / det;
	inv.m[1][2] = -(A.m[0][0] * A.m[1][2] - A.m[0][2] * A.m[1][0]) / det;

	inv.m[2][0] = (A.m[1][0] * A.m[2][1] - A.m[1][1] * A.m[2][0]) / det;
	inv.m[2][1] = -(A.m[0][0] * A.m[2][1] - A.m[0][1] * A.m[2][0]) / det;
	inv.m[2][2] = (A.m[0][0] * A.m[1][1] - A.m[0][1] * A.m[1][0]) / det;

	return inv;
}

// ============================================================
// 向量运算
// ============================================================

/**
 * @brief 向量加法
 * @param a 向量 a
 * @param b 向量 b
 * @return 向量 r = a + b
 */
Vec3 vec3_add(Vec3 a, Vec3 b)
{
	Vec3 r = {a.x + b.x, a.y + b.y, a.z + b.z};
	return r;
}

/**
 * @brief 向量减法
 * @param a 向量 a
 * @param b 向量 b
 * @return 向量 r = a - b
 */
Vec3 vec3_sub(Vec3 a, Vec3 b)
{
	Vec3 r = {a.x - b.x, a.y - b.y, a.z - b.z};
	return r;
}

/**
 * @brief 向量数乘
 * @param a 向量 a
 * @param k 标量 k
 * @return 向量 r = a * k
 */
Vec3 vec3_scale(Vec3 a, float k)
{
	Vec3 r = {a.x * k, a.y * k, a.z * k};
	return r;
}

/**
 * @brief 向量点积
 * @param a 向量 a
 * @param b 向量 b
 * @return 点积 a·b
 * @details 点积 a·b = |a||b|cosθ
 * @details 用途：投影，取 z 分量就是 a·[0,0,1]
 */
float vec3_dot(Vec3 a, Vec3 b)
{
	return a.x * b.x + a.y * b.y + a.z * b.z;
}

/**
 * @brief 向量叉积
 * @param a 向量 a
 * @param b 向量 b
 * @return 叉积 a×b
 * @details 叉积 a×b，右手法则
 */
Vec3 vec3_cross(Vec3 a, Vec3 b)
{
	Vec3 r;
	r.x = a.y * b.z - a.z * b.y;
	r.y = a.z * b.x - a.x * b.z;
	r.z = a.x * b.y - a.y * b.x;
	return r;
}

/**
 * @brief 向量模长
 * @param a 向量 a
 * @return 模长 |a|
 */
float vec3_norm(Vec3 a)
{
	return sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
}

/**
 * @brief 向量归一化
 * @param a 向量 a
 * @return 归一化向量
 * @details 将向量 a 归一化，使其模长为 1
 */
Vec3 vec3_normalize(Vec3 a)
{
	float n = vec3_norm(a);
	if (n < 1e-9f)
		return a;
	return vec3_scale(a, 1.0f / n);
}


/*====================== 生成波形 =====================*/
/**
 * @brief 线性扫频生成器
 * @return 当前的电压目标值
 */
float GIMBAL_WaveSweep(void)
{
	  static uint32_t last_tick = 0U;
    static uint8_t initialized = 0U;
    static float sweep_time = SWEEP_TIME_S;  //累计扫频时间，单位s

    uint32_t now_tick = HAL_GetTick();

    if (initialized == 0U)
    {
        last_tick = now_tick;
        initialized = 1U;
    }

    float dt = (uint32_t)(now_tick - last_tick) * 0.001f;
    last_tick = now_tick;
    
    sweep_time += dt;
    
    // 如果扫频结束，归零（或者重新开始）
    if (sweep_time > sweep_duration) {
        sweep_time = 0.0f;
        // 可选：停止测试
        // return 0.0f; 
    }
    
    // 计算当前时刻的瞬时频率 (线性递增)
    // f(t) = f_start + (f_end - f_start) * (t / T)
    float current_f = sweep_start_hz + (sweep_end_hz - sweep_start_hz) * (sweep_time / sweep_duration);
    
    // 计算当前相位
    // 注意：对于变频信号，相位是频率的积分。
    // 为了简化单片机计算，我们直接使用瞬时频率乘时间（这会导致一定的非线性，但如果是慢速扫频，工程上足够用）
    // 更严谨的写法是 phase += 2 * PI * current_f * dt;
    static float phase = 0.0f;
    phase += 2.0f * 3.1415926f * current_f * dt;
    
    // 防止相位溢出
    if (phase > 2.0f * 3.1415926f) {
        phase -= 2.0f * 3.1415926f;
    }
    
    // 生成正弦波电压
    return sweep_amp * sinf(phase);
}



/**
 * @brief 生成周期性阶跃方波，首次调用从低电平开始
 * @return 当前方波目标值
 */
float GIMBAL_WaveStep(void)
{
    static bool initialized = false;
    static uint32_t last_tick = 0U;
    static uint32_t phase_ms = 0U;

    uint32_t now_tick = HAL_GetTick();
    uint32_t period_ms = 2U * GIMBAL_STEP_HOLD_MS;

    if (!initialized)
    {
        last_tick = now_tick;
        phase_ms = 0U;
        initialized = true;
        return GIMBAL_STEP_LOW_VALUE;
    }

    uint32_t elapsed_ms = (uint32_t)(now_tick - last_tick);
    last_tick = now_tick;

    //累计实际时间，并循环到当前周期内
    phase_ms = (uint32_t)(
        ((uint64_t)phase_ms + elapsed_ms) % period_ms
    );

    return (phase_ms < GIMBAL_STEP_HOLD_MS)
         ? GIMBAL_STEP_LOW_VALUE
         : GIMBAL_STEP_HIGH_VALUE;
}


 /**
  * @brief 生成pitch正弦目标，单位deg
  * @param control 云台对象，失能时复位相位
  */
 //ω = 2π/T
 //y = A·sin(ωx + φ) + C
 //y = A·cos(ωx + φ) + C
float GIMBAL_WaveSin(void)
 {
     static uint32_t last_tick;
     static float phase_rad;
     uint32_t now_tick = HAL_GetTick();
     float dt_s = (uint32_t)(now_tick - last_tick) * 0.001f;
     last_tick = now_tick;
     phase_rad = fmodf(phase_rad + 6.283185307f * sin_frequency_hz * dt_s, 6.283185307f);    //fmodf单精度浮点取余函数    
     return sin_amplitude_deg * sinf(phase_rad);
 }


/**
 * @brief 生成周期梯形波，首次调用从下限开始上升
 * @return 当前目标值，单位与上下限配置一致
 */
float GIMBAL_WaveTrapezoid(void)
{
    static bool initialized = false;
    static uint32_t last_tick = 0U;
    static uint32_t phase_ms = 0U;

    const uint32_t rise_end_ms = GIMBAL_TRAP_RISE_MS;
    const uint32_t up_hold_end_ms =
        GIMBAL_TRAP_RISE_MS + GIMBAL_TRAP_UP_HOLD_MS;
    const uint32_t fall_end_ms =
        GIMBAL_TRAP_RISE_MS + GIMBAL_TRAP_UP_HOLD_MS +
        GIMBAL_TRAP_FALL_MS;
    const uint32_t period_ms =
        GIMBAL_TRAP_RISE_MS + GIMBAL_TRAP_UP_HOLD_MS +
        GIMBAL_TRAP_FALL_MS + GIMBAL_TRAP_DOWN_HOLD_MS;

    const float amplitude =
        GIMBAL_TRAP_UP_VALUE - GIMBAL_TRAP_DOWN_VALUE;
   
    uint32_t now_tick = HAL_GetTick();

    if (!initialized)
    {
        initialized = true;
        last_tick = now_tick;
        phase_ms = 0U;
        return GIMBAL_TRAP_DOWN_VALUE;
    }

    uint32_t elapsed_ms = (uint32_t)(now_tick - last_tick);
    last_tick = now_tick;

    //累计实际经过时间，任务延迟时恢复到当前应处相位
    phase_ms = (uint32_t)(
        ((uint64_t)phase_ms + elapsed_ms) % period_ms
    );

    if (phase_ms < rise_end_ms)
    {
        float ratio = (float)phase_ms /
                      (float)GIMBAL_TRAP_RISE_MS;

        return GIMBAL_TRAP_DOWN_VALUE + amplitude * ratio;
    }

    if (phase_ms < up_hold_end_ms)
    {
        return GIMBAL_TRAP_UP_VALUE;
    }

    if (phase_ms < fall_end_ms)
    {
        float ratio = (float)(phase_ms - up_hold_end_ms) /
                      (float)GIMBAL_TRAP_FALL_MS;

        return GIMBAL_TRAP_UP_VALUE - amplitude * ratio;
    }

    return GIMBAL_TRAP_DOWN_VALUE;
}


/**
 * @brief 一阶低通滤波
 * @return 
 */
float FirstOrderFilter(float new_value) {
    // 核心公式
	  float last_filtered_value = LAST_F_VALUE;
    float filtered_value = ALPHA * new_value + (1.0f - ALPHA) * last_filtered_value;
    // 更新历史值
    last_filtered_value = filtered_value;
    return filtered_value;
}