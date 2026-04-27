#include "bsp_hwt101.h"

#include "bsp_hwt101_port.h"

#define HWT101_REG_SAVE         0x00 // 保存/重启/恢复出厂
#define HWT101_REG_CALSE        0x01 // 手动获取零偏
#define HWT101_REG_RRATE        0x03 // 输出速率
#define HWT101_REG_BAUD         0x04 // 串口波特率
#define HWT101_REG_IICADDR      0x1A // 设备地址
#define HWT101_REG_LEDOFF       0x1B // 关闭LED灯
#define HWT101_REG_READADDR     0x27 // 读取寄存器
#define HWT101_REG_VERSION      0x2E // 版本号
#define HWT101_REG_YYMM         0x30 // 年月
#define HWT101_REG_DDHH         0x31 // 日时
#define HWT101_REG_MMSS         0x32 // 分秒
#define HWT101_REG_MS           0x33 // 毫秒
#define HWT101_REG_GY           0x38 // 角速度Y
#define HWT101_REG_GZ           0x39 // 角速度Z
#define HWT101_REG_YAW          0x3F // 航向角
#define HWT101_REG_AUTOPTP      0x41 // 自动获取零偏峰值
#define HWT101_REG_AUTOT        0x43 // 自动获取零偏时间
#define HWT101_REG_AUTOTH       0x44 // 自动获取零偏阈值
#define HWT101_REG_WORKMODE     0x48 // 工作模式
#define HWT101_REG_GYROPTP      0x4A // Z轴静止峰峰值
#define HWT101_REG_GPTPTIME     0x4B // Z轴峰峰值获取时间
#define HWT101_REG_GYROBAIS     0x4C // Z轴零偏值
#define HWT101_REG_GBAISTIME    0x4D // Z轴零偏获取时间
#define HWT101_REG_GSTATICTHRE  0x4E // Z轴静止阈值
#define HWT101_REG_GSTATICTIME  0x4F // Z轴稳定时间
#define HWT101_REG_PGSCALE      0x50 // Z轴标定因素P
#define HWT101_REG_GSCALERANGE  0x52 // Z轴校准角度
#define HWT101_REG_GYROCALITHR  0x61 // 静态检测阈值
#define HWT101_REG_GYROCALTIME  0x63 // 陀螺仪自动校准时间
#define HWT101_REG_KEY          0x69 // 解锁
#define HWT101_REG_WERROR       0x6A // 陀螺仪变化值
#define HWT101_REG_WZTIME       0x6E // 角速度连续静止时间
#define HWT101_REG_WZSTATIC     0x6F // 角速度积分阈值
#define HWT101_REG_MODDELAY     0x74 // 485数据应答延时
#define HWT101_REG_CALIYAW      0x76 // Z轴角度归零

#define HWT101_KEY  0xB588 // 解锁值

float hwt101_yawSpeed;
float hwt101_yawSpeedOriginal;
float hwt101_yaw;
uint16_t hwt101_version;

void HWT101_WriteReg(uint8_t addr, uint16_t data)
{
  uint8_t buffer[5];
  buffer[0] = 0xFF;
  buffer[1] = 0xAA;
  buffer[2] = addr;
  buffer[3] = data & 0xFF;
  buffer[4] = (data >> 8) & 0xFF;
  HWT101_Port_Transmit(buffer, 5);
}

void HWT101_ReadReg(uint8_t addr)
{
  HWT101_WriteReg(HWT101_REG_READADDR, addr);
}

void HWT101_Init(void)
{
  HWT101_Port_Init();

  HWT101_SetOutputRate(HWT101_OUTPUT_RATE_50Hz);
}

void HWT101_SetOutputRate(uint8_t rate)
{
  HWT101_WriteReg(HWT101_REG_KEY, HWT101_KEY);
  HAL_Delay(200);
  HWT101_WriteReg(HWT101_REG_RRATE, rate);
}

float HWT101_GetYawSpeed(void)
{
  return hwt101_yawSpeed;
}

float HWT101_GetYawSpeedOriginal(void)
{
  return hwt101_yawSpeedOriginal;
}

float HWT101_GetYaw(void)
{
  return hwt101_yaw;
}

uint16_t HWT101_GetVersion(void)
{
  return hwt101_version;
}

void HWT101_ReceiveCallback(uint8_t *data, uint32_t length)
{
  // 当前正在解析的帧的起始位置
  uint32_t frameStart = 0;
  // 若剩余数据足够一个数据帧，解析数据帧
  while(length - frameStart >= 11) {
    // 帧头错误，跳过当前字节
    if(data[frameStart] != 0x55) {
      ++frameStart;
      continue;
    }
    // 数据类型错误，跳过当前字节
    if(data[frameStart + 1] != 0x52 && data[frameStart + 1] != 0x53) {
      ++frameStart;
      continue;
    }
    // 计算校验位
    uint8_t sum = 0;
    for(uint8_t i = 0; i < 10; ++i) {
      sum += data[frameStart + i];
    }
    // 校验错误，跳过当前字节
    if(data[frameStart + 10] != sum) {
      ++frameStart;
      continue;
    }
    // 活到这说明帧正确
    // 如果是角速度输出，忽略
    // if(data[frameStart + 1] == 0x52) {
    //   uint8_t RWzL = data[frameStart + 4];
    //   uint8_t RWzH = data[frameStart + 5];
    //   uint8_t WzL = data[frameStart + 6];
    //   uint8_t WzH = data[frameStart + 7];
    //   hwt101_yawSpeedOriginal = (float)(int16_t)((RWzH << 8) | RWzL) / 32768.0f * 2000.0f;
    //   hwt101_yawSpeed = (float)(int16_t)((WzH << 8) | WzL) / 32768.0f * 2000.0f;
    // }
    // 如果是角度输出0
    if(data[frameStart + 1] == 0x53) {
      uint8_t YawL = data[frameStart + 6];
      uint8_t YawH = data[frameStart + 7];
      uint8_t VL = data[frameStart + 8];
      uint8_t VH = data[frameStart + 9];
      hwt101_yaw = (float)(int16_t)((YawH << 8) | YawL) / 32768.0f * 180.0f;
      hwt101_version = (VH << 8) | VL;
    }
    frameStart += 11;
  }
}

void HWT_Test(void)
{
  // HWT101_WriteReg(HWT101_REG_KEY, HWT101_KEY);
  // HAL_Delay(200);
  // HWT101_WriteReg(HWT101_REG_WORKMODE, 0x0001);
}
