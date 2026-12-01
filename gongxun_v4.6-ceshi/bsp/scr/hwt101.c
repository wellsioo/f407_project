#include "hwt101.h"
#include "bsp_usart.h"

#if APP_IMU_MODEL == APP_IMU_CY61E
#include <string.h>
#include "CY61E_driver.h" /* 复用例程的校准超时和协议定义。 */

typedef enum {
    CY61E_QUICK_CAL_IDLE = 0,
    CY61E_QUICK_CAL_WAITING,
    CY61E_QUICK_CAL_RUNNING,
    CY61E_QUICK_CAL_OK,
    CY61E_QUICK_CAL_FAILED,
    CY61E_QUICK_CAL_TIMEOUT,
    CY61E_QUICK_CAL_TX_ERROR
} CY61E_QuickCalStatus_t;

static CY61E_Stream s_cy61e_stream;
static volatile CY61E_QuickCalStatus_t s_cy61e_calibration_status;

static void CY61E_UpdateQuickCal(uint16_t status)
{
    uint16_t state = status & 0x000FU;
    /* 和例程一致，先见到本次校准中(7)，才接受成功(11)或失败(3)。 */
    if (s_cy61e_calibration_status == CY61E_QUICK_CAL_WAITING && state == 7U) {
        s_cy61e_calibration_status = CY61E_QUICK_CAL_RUNNING;
    } else if (s_cy61e_calibration_status == CY61E_QUICK_CAL_RUNNING) {
        if (state == 11U) s_cy61e_calibration_status = CY61E_QUICK_CAL_OK;
        else if (state == 3U) s_cy61e_calibration_status = CY61E_QUICK_CAL_FAILED;
    }
}
#else
int hwt101_data[2]={0};
#endif
volatile float yaw=0;    //陀螺仪的角度
static volatile uint32_t s_hwt101_frame_count=0;
static volatile uint32_t s_hwt101_last_update_ms=0;

float kp=-2.3f,kd=-0.1f;
float my_abs_1(float num) 
{
    return (num < 0) ? -num : num;
}

void Limit(float Soruce,float Limit_Max,float Limit_Min)
{
	if(Soruce>Limit_Max)   Soruce=Limit_Max;
	if(Soruce<Limit_Min)   Soruce=Limit_Min;
}

float imu_pid(float hope)
{
	static float err;
	static float err_last_dev;
	static float err_last;
	float out;
	
//	(*para).err = yaw - hope;
     err=yaw - hope;
     /* 原料定位目标已转换为IMU原始航向；±180度跳变取最短角差，
      * 不改变零点。此处直接使用本次yaw计算，避免外部快照过时造成绕大圈。
      */
     while(err>180.0f) err-=360.0f;
     while(err<=-180.0f) err+=360.0f;
//	(*para).err_last_dev = (*para).err - (*para).err_last;
	    err_last_dev=err-err_last;
//	(*para).out = (*para).kp*(*para).err + (*para).kd*(*para).err_last_dev;
	     out=kp*err+kd*err_last_dev;
//	(*para).err_last =  (*para).err;
				err_last=err;
//	(*para).err_add+=(*para).err;
	if(my_abs_1(err)>50&&my_abs_1(err)<100)
	{
		Limit(out,210,-210);
	}
	else if(my_abs_1(err)>15&&my_abs_1(err)<=50)
	{
		Limit(out,70,-70);
	}
	else if(my_abs_1(err)>=0&&my_abs_1(err)<=15)
	{
		Limit(out,40,-40);
	}	
	
	
	if(out<1&&out>0)
	{
		out=1;
	}
	else if(out>-1&&out<0)
	{
		out=-1;
	}
	
//	if((*para).out<0)(*para).out=-(*para).out;
	
	return out;
}


#if APP_IMU_MODEL == APP_IMU_HWT101
/**
  * @brief HWT101的数据验证
  * @param 
  * @retval 无
  */
void hwt101_Get(void)
{
    int16_t raw = (int16_t)((hwt101_data[1] << 8) | hwt101_data[0]);
    yaw = (float)raw / 32768.0f * 180.0f;
}

static uint8_t HWT101_ChecksumOk(const uint8_t *frame)
{
	uint8_t sum=0;
	uint8_t i;
	for(i=0;i<10U;i++) sum=(uint8_t)(sum+frame[i]);
	return (sum==frame[10]) ? 1U : 0U;
}
#endif

void USART6_IRQHandler_uaer(uint16_t size)
{
    uint16_t i;
#if APP_IMU_MODEL == APP_IMU_CY61E
    uint8_t bytes[HWT101_RX_BUFFER_SIZE];
    CY61E_Frame frame;
    CY61E_Telemetry telemetry;
#endif

    HAL_UART_DMAStop(&huart6);
    if (size > HWT101_RX_BUFFER_SIZE) size = HWT101_RX_BUFFER_SIZE;

#if APP_IMU_MODEL == APP_IMU_CY61E
    /* DMA回调可能只收到半帧。先拷贝并恢复接收，再续上前一批数据。 */
    memcpy(bytes, RXbuf6, size);
    HWT101_ResReceiveToIdle_DMA();
    for (i = 0U; i < size; ++i) {
        CY61E_StreamPush(&s_cy61e_stream, bytes[i]);
        while (CY61E_StreamNext(&s_cy61e_stream, &frame, 0U)) {
            if (frame.type == CY61E_FRAME_TELEMETRY &&
                CY61E_DecodeTelemetry(frame.bytes, frame.length, &telemetry)) {
                CY61E_UpdateQuickCal(telemetry.status);
                /* 正在校准的帧不作为导航航向。 */
                if ((telemetry.status & CY61E_STATUS_CALIBRATING) != 0U) continue;
                yaw = telemetry.euler_deg[2];
                s_hwt101_last_update_ms = HAL_GetTick();
                s_hwt101_frame_count++;
            }
        }
    }
#else
	/* Search the DMA block for a complete 0x55 0x53 angle frame. */
	for(i=0U;(i+10U)<size;i++)
	{
		if(RXbuf6[i]==0x55U && RXbuf6[i+1U]==0x53U &&
		   HWT101_ChecksumOk(&RXbuf6[i]))
		{
			int16_t raw=(int16_t)(((uint16_t)RXbuf6[i+7U]<<8) |
			                       RXbuf6[i+6U]);
			hwt101_data[0]=RXbuf6[i+6U];
			hwt101_data[1]=RXbuf6[i+7U];
			yaw=(float)raw/32768.0f*180.0f;
			s_hwt101_last_update_ms=HAL_GetTick();
			s_hwt101_frame_count++;
			i+=10U;
		}
	}
	HWT101_ResReceiveToIdle_DMA();
#endif
}

void IMU_OnUartError(void)
{
#if APP_IMU_MODEL == APP_IMU_CY61E
    /* 串口错误后丢弃未收完的帧，等待下一帧重新同步。 */
    s_cy61e_stream.used = 0U;
#endif
    HWT101_ResReceiveToIdle_DMA();
}

void HWT101_GetSnapshot(HWT101_Snapshot_t *snapshot)
{
	uint32_t primask;
	if(snapshot==0) return;
	primask=__get_PRIMASK();
	__disable_irq();
	snapshot->yaw_deg=yaw;
	snapshot->frame_count=s_hwt101_frame_count;
	snapshot->last_update_ms=s_hwt101_last_update_ms;
	if(primask==0U) __enable_irq();
}

uint8_t HWT101_IsOnline(uint32_t timeout_ms)
{
	HWT101_Snapshot_t snapshot;
	HWT101_GetSnapshot(&snapshot);
	if(snapshot.frame_count==0U) return 0U;
	return ((uint32_t)(HAL_GetTick()-snapshot.last_update_ms)<=timeout_ms)
	       ? 1U : 0U;
}


#if APP_IMU_MODEL == APP_IMU_CY61E
static void CY61E_QuickCalibrate(void)
{
    uint8_t command[8];
    const uint8_t params[4] = {0U};
    uint32_t started_ms;
    uint32_t primask;

    CY61E_BuildCommand(0x1CU, params, command);
    s_cy61e_calibration_status = CY61E_QUICK_CAL_WAITING;
    if (HAL_UART_Transmit(&huart6, command, sizeof(command), 20U) != HAL_OK) {
        s_cy61e_calibration_status = CY61E_QUICK_CAL_TX_ERROR;
        return;
    }

    /* 此时RTOS尚未启动，USART6仍由DMA中断处理。 */
    started_ms = HAL_GetTick();
    while ((s_cy61e_calibration_status == CY61E_QUICK_CAL_WAITING ||
            s_cy61e_calibration_status == CY61E_QUICK_CAL_RUNNING) &&
           HAL_GetTick() - started_ms < CY61E_CAL_TIMEOUT_MS) {
        HAL_Delay(5U);
    }

    /* 不覆盖刚好在超时边缘收到的校准结果。 */
    primask = __get_PRIMASK();
    __disable_irq();
    if (s_cy61e_calibration_status == CY61E_QUICK_CAL_WAITING ||
        s_cy61e_calibration_status == CY61E_QUICK_CAL_RUNNING) {
        s_cy61e_calibration_status = CY61E_QUICK_CAL_TIMEOUT;
    }
    if (primask == 0U) __enable_irq();
}
#endif

void IMU_Start(void)
{
#if APP_IMU_MODEL == APP_IMU_CY61E
    uint8_t command[8];
    const uint8_t params[4] = {0U};
    CY61E_StreamInit(&s_cy61e_stream);
#endif

    HWT101_ResReceiveToIdle_DMA();
#if APP_IMU_MODEL == APP_IMU_CY61E
    /* 复位后静止校准，完成或超时后沿用例程的航向清零顺序。 */
    HAL_Delay(500U);
    CY61E_QuickCalibrate();
    CY61E_BuildCommand(0x1EU, params, command);
    (void)HAL_UART_Transmit(&huart6, command, sizeof(command), 20U);
    HAL_Delay(500U);
#else
    Hwt101_Yaw_Res();
#endif
}

#if APP_IMU_MODEL == APP_IMU_HWT101
uint8_t A101_1[]={0xFF,0xAA,0x76,0x00,0x00};  //Z轴角度归零
uint8_t A101_2[]={0xFF,0xAA,0x48,0x01,0x00};   
uint8_t A101_3[]={0xFF,0xAA,0x48,0x00,0x00};
void Hwt101_Yaw_Res(void)
{
	UART_SendbyteOne(&huart6,A101_1,5);
	HAL_Delay(500);
}
void hwt101_JiaoZun(void)
{
	uint8_t i=0;
  UART_SendbyteOne(&huart6,A101_2,5);
	for(i=0;i<22;i++) HAL_Delay(1000);
	UART_SendbyteOne(&huart6,A101_3,5);
}
#endif
