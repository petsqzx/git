// 个人文件
#include "IMU.h"
#include "BSP_Math.h"
#include "BSP_UART.h"
// 提供文件
#include "string.h"

IMU_Data imu;

/**
 * @brief 解析统一帧中的IMU部分（偏移 1~44）
 * @param imu IMU数据结构体指针
 * @param frame 完整统一帧
 * @param len 数据帧长度
 */
uint8_t IMU_Data_Parse(IMU_Data *imu, const uint8_t *frame, uint16_t len)
{
	if (imu == NULL || frame == NULL || len != UNIFIED_FRAME_LEN ||
		frame[0] != IMU_FRAME_HEAD ||
		frame[45] != UNIFIED_FRAME_MID ||
		frame[67] != UNIFIED_FRAME_TAIL)
		return 0U;

	float roll, pitch, yaw, wx, wy, wz, ax, ay, az;
	memcpy(&wx, &frame[1], 4U); // 角速度
	memcpy(&wy, &frame[5], 4U);
	memcpy(&wz, &frame[9], 4U);
	memcpy(&ax, &frame[13], 4U); // 线加速度
	memcpy(&ay, &frame[17], 4U);
	memcpy(&az, &frame[21], 4U);
	memcpy(&roll, &frame[25], 4U); // 欧拉角
	memcpy(&pitch, &frame[29], 4U);
	memcpy(&yaw, &frame[33], 4U);
	memcpy(&imu->timestamp, &frame[37], 8U); // 时间戳(微秒)

	Mat3 R_x = Rx(-IMU_ROTATE_ROLL * DEG2RAD);
	Mat3 R_y = Ry(-IMU_ROTATE_PITCH * DEG2RAD);
	Mat3 R_z = Rz(-IMU_ROTATE_YAW * DEG2RAD);

	Mat3 R_back = mat3_mul(R_x, mat3_mul(R_y, R_z));

	Vec3 w_imu = {wx, wy, wz};
	Vec3 a_imu = {ax, ay, az};
	Mat3 R_WG = eulerToMatrix(roll, pitch, yaw);

	Mat3 R_WG_back = mat3_mul(R_WG, R_back);
	Vec3 w_back = mat3_mul_vec(R_back, w_imu);
	Vec3 a_back = mat3_mul_vec(R_back, a_imu);

	matrixToEuler(R_WG_back, &roll, &pitch, &yaw);
	imu->roll = Wrap_pi_deg(roll);          //欧拉角
	imu->pitch = Wrap_pi_deg(pitch);
	imu->yaw = Wrap_pi_deg(-yaw);
	imu->wx = w_back.x;
	imu->wy = w_back.y;
	imu->wz = w_back.z;
	imu->ax = a_back.x;
	imu->ay = a_back.y;
	imu->az = a_back.z;

	return 1U;
}
