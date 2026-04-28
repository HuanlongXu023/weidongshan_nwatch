/*
 * Project: N|Watch
 * Author: Zak Kemble, contact@zakkemble.co.uk
 * Copyright: (C) 2013 by Zak Kemble
 * License: GNU GPL v3 (see License.txt)
 * Web: http://blog.zakkemble.co.uk/diy-digital-wristwatch/
 */
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#include "cmsis_os.h"
#include "FreeRTOS.h"                   // ARM.FreeRTOS::RTOS:Core
#include "task.h"                       // ARM.FreeRTOS::RTOS:Core
#include "event_groups.h"               // ARM.FreeRTOS::RTOS:Event Groups
#include "semphr.h"                     // ARM.FreeRTOS::RTOS:Core

#include "draw.h"
#include "resources.h"

#include "driver_lcd.h"
#include "driver_ir_receiver.h"
#include "driver_rotary_encoder.h"
#include "driver_mpu6050.h"
#include "driver_dht11.h"

#include "beep.h"

#define NOINVERT	false
#define INVERT		true

#define sprintf_P  sprintf
#define PSTR(a)  a

#define PLATFORM_WIDTH	12
#define PLATFORM_HEIGHT	4
#define UPT_MOVE_NONE	0
#define UPT_MOVE_RIGHT	1
#define UPT_MOVE_LEFT	2
#define BLOCK_COLS		32
#define BLOCK_ROWS		5  // 5 32
#define BLOCK_COUNT		(BLOCK_COLS * BLOCK_ROWS)

typedef struct{
	float x;
	float y;
	float velX;
	float velY;
}s_ball;

static const byte block[] ={
	0x07,0x07,0x07,
};  // 8 3

static const byte platform[] ={
	0x60,0x70,0x50,0x10,0x30,0xF0,0xF0,0x30,0x10,0x50,0x70,0x60,
};

static const byte ballImg[] ={
	0x03,0x03,
};

static const byte clearImg[] ={
	0,0,0,0,0,0,0,0,0,0,0,0,
};

static bool btnExit(void);
static bool btnRight(void);
static bool btnLeft(void);
void game1_draw(void);

static byte uptMove;
static s_ball ball;
static bool* blocks;
static byte lives, lives_origin;
static uint score;
static byte platformX;

static uint32_t g_xres, g_yres, g_bpp;
static uint8_t *g_framebuffer;
static QueueSetHandle_t g_xQueueSetInput; /* 输入设备的队列集 */
static QueueHandle_t g_xQueuePlatform; /* 挡球板队列 */
static QueueHandle_t g_xQueueIR;
static QueueHandle_t g_xQueueRotary;
static QueueHandle_t g_xQueueMPU6050; /* MPU6050队列 */
static TimerHandle_t g_TimerDHT11;

/* 挡球板任务 */
/**********************************************************************
 * 函数名称： platform_task
 * 功能描述： 挡球板控制任务,根据输入控制挡球板左右移动
 * 输入参数： params - 任务参数(未使用)
 * 输出参数： 无
 * 返 回 值： 无
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/09/08	     V1.0	  韦东山	      创建
 ***********************************************************************/
static void platform_task(void *params)
{
	/* 使用临时变量保存挡球板X坐标,避免直接操作全局变量 */
	byte platformXtmp = platformX;
	
	/* 输入数据结构体,用于接收队列中的控制命令 */
	struct input_data idata;

	/* ========== 初始显示挡球板 ========== */
	/* 在屏幕底部绘制挡球板 */
	/* 参数: X坐标, Y坐标(屏幕高度-8), 图像数据, 宽度12, 高度8, 不反色, 偏移0 */
	draw_bitmap(platformXtmp, g_yres - 8, platform, 12, 8, NOINVERT, 0);
	
	/* 刷新挡球板区域到屏幕 */
	draw_flushArea(platformXtmp, g_yres - 8, 12, 8);
	
	/* ========== 主循环:持续监听输入并更新挡球板位置 ========== */
	while (1)
	{
		/* ========== 从队列中读取控制命令 ========== */
		/* 阻塞等待挡球板队列中的数据 */
		/* 该队列接收来自InputTask处理后的输入数据 */
		/* (InputTask会将红外、旋转编码器、MPU6050的数据统一转换为移动命令) */
		xQueueReceive(g_xQueuePlatform, &idata, portMAX_DELAY);
		
		/* 将接收到的命令保存到全局变量uptMove */
		/* idata.val可能的值: UPT_MOVE_NONE(不动), UPT_MOVE_RIGHT(右移), UPT_MOVE_LEFT(左移) */
		uptMove = idata.val;
						
		/* ========== 隐藏当前位置的挡球板 ========== */
		/* 在旧位置绘制空白图像,实现"擦除"效果 */
		draw_bitmap(platformXtmp, g_yres - 8, clearImg, 12, 8, NOINVERT, 0);
		draw_flushArea(platformXtmp, g_yres - 8, 12, 8);
		
		/* ========== 根据移动命令更新挡球板位置 ========== */
		/* 如果命令是向右移动 */
		if(uptMove == UPT_MOVE_RIGHT)
			platformXtmp += 3;  // X坐标增加3个像素(向右移动)
		/* 如果命令是向左移动 */
		else if(uptMove == UPT_MOVE_LEFT)
			platformXtmp -= 3;  // X坐标减少3个像素(向左移动)
		
		/* 重置移动命令为不移动 */
		uptMove = UPT_MOVE_NONE;
		
		/* ========== 边界检查:确保挡球板不超出屏幕 ========== */
		/* 如果X坐标下溢(变成很大的负数,实际上>250) */
		if(platformXtmp > 250)
			platformXtmp = 0;  // 重置到左边界
		/* 如果X坐标超出右边界 */
		else if(platformXtmp > g_xres - PLATFORM_WIDTH)
			platformXtmp = g_xres - PLATFORM_WIDTH;  // 限制在右边界
		
		/* ========== 在新位置绘制挡球板 ========== */
		draw_bitmap(platformXtmp, g_yres - 8, platform, 12, 8, NOINVERT, 0);
		draw_flushArea(platformXtmp, g_yres - 8, 12, 8);
		
		/* ========== 更新全局变量 ========== */
		/* 将新位置保存到全局变量,供game1_draw中的碰撞检测使用 */
		platformX = platformXtmp;
	}
}


/**********************************************************************
 * 函数名称： ProcessIRData
 * 功能描述： 读取红外遥控器键值并转换为游戏控制键,写入挡球板队列
 * 输入参数： 无
 * 输出参数： 无
 * 返 回 值： 无
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/09/02	     V1.0	  韦东山	      创建
 ***********************************************************************/
static void ProcessIRData(void)
{
	struct ir_data idata;
	static struct input_data input;
	
	xQueueReceive(g_xQueueIR, &idata, 0);
	
	if (idata.val == IR_KEY_LEFT)
	{
		input.dev = idata.dev;
		input.val = UPT_MOVE_LEFT;
	}
	else if (idata.val == IR_KEY_RIGHT)
	{
		input.dev = idata.dev;
		input.val = UPT_MOVE_RIGHT;
	}
	else if (idata.val == IR_KEY_REPEAT)
	{
		/* 保持不变 */;
	}
	else
	{
		input.dev = idata.dev;
		input.val = UPT_MOVE_NONE;
	}
	
	/* 写挡球板队列 */
	xQueueSend(g_xQueuePlatform, &input, 0);
}

/**********************************************************************
 * 函数名称： ProcessRotaryData
 * 功能描述： 读取旋转编码器数据并转换为游戏控制键,写入挡球板队列
 * 输入参数： 无
 * 输出参数： 无
 * 返 回 值： 无
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/09/02	     V1.0	  韦东山	      创建
 ***********************************************************************/
static void ProcessRotaryData(void)
{
	struct rotary_data rdata;
	struct input_data idata;
	int left;
	int i, cnt;
	
	/* 读旋转编码器队列 */
	xQueueReceive(g_xQueueRotary, &rdata, 0);
			 
	/* 处理数据 */
	/* 判断速度: 负数表示向左转动, 正数表示向右转动 */
	if (rdata.speed < 0)
	{
		left = 1;
		rdata.speed = 0 - rdata.speed;
	}
	else
	{
		left = 0;
	}
	
	//cnt = rdata.speed / 10;
	//if (!cnt)
	//	cnt = 1;
	if (rdata.speed > 100)
		cnt = 4;
	else if (rdata.speed > 50)
		cnt = 2;
	else
		cnt = 1;
			
	/* 写挡球板队列 */
	idata.dev = 1;
	idata.val = left ? UPT_MOVE_LEFT : UPT_MOVE_RIGHT;
	for (i = 0; i < cnt; i++)
	{
		xQueueSend(g_xQueuePlatform, &idata, 0);
	}
}

/**********************************************************************
 * 函数名称： ProcessMPU6050Data
 * 功能描述： 读取MPU6050D的角度值并转换为游戏控制键,写入挡球板队列
 * 输入参数： 无
 * 输出参数： 无
 * 返 回 值： 无
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/09/05	     V1.0	  韦东山	      创建
 ***********************************************************************/
static void ProcessMPU6050Data(void)
{
	struct mpu6050_data mdata;
	struct input_data idata;
	
	/* 读旋转编码器队列 */
	xQueueReceive(g_xQueueMPU6050, &mdata, 0);
			
	/* 处理数据 */
	/* 判断角度, 大于90度表示往左移动挡球板, 小于90度表示往右移动挡球板 */
	if (mdata.angle_x > 90)
	{
		idata.val = UPT_MOVE_LEFT;
	}
	else if(mdata.angle_x < 90)
	{
		idata.val = UPT_MOVE_RIGHT;
	}
	else
	{
		idata.val = UPT_MOVE_NONE;
	}
	
	/* 写挡球板队列 */
	idata.dev = 2;
	xQueueSend(g_xQueuePlatform, &idata, 0);
}

/**********************************************************************
 * 函数名称： InputTask
 * 功能描述： 输入任务,检测多个输入设备并调用对应处理函数
 * 输入参数： params - 未使用
 * 输出参数： 无
 * 返 回 值： 无
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/09/02	     V1.0	  韦东山	      创建
 ***********************************************************************/
static void InputTask(void *params)
{
	QueueSetMemberHandle_t xQueueHandle;
	
	while (1)
	{
		/* 读队列集, 得到有数据的队列句柄 */
		xQueueHandle = xQueueSelectFromSet(g_xQueueSetInput, portMAX_DELAY);
		
		if (xQueueHandle)
		{
			/* 读队列句柄得到数据,处理数据 */
			if (xQueueHandle == g_xQueueIR)
			{
				ProcessIRData();
			}
			else if (xQueueHandle == g_xQueueRotary)
			{
				ProcessRotaryData();
			}			
			else if (xQueueHandle == g_xQueueMPU6050)
			{
				ProcessMPU6050Data();
			}			
		}
	}
}

/**********************************************************************
 * 函数名称： GameSoundTimer_Func
 * 功能描述： 游戏声音的定时器函数,用来停止声音
 * 输入参数： 无
 * 输出参数： 无
 * 返 回 值： 无
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/09/08	     V1.0	  韦东山	      创建
 ***********************************************************************/
static void DHT11Timer_Func( TimerHandle_t xTimer )
{
	int hum, temp;
	int err;
	char buff[16];
	
	/* 读取DHT11的温湿度 */
	/* 暂停调度器 */
	vTaskSuspendAll();
	err = DHT11_Read(&hum, &temp);
	/* 恢复调度器 */
	xTaskResumeAll();

	

	if (0 == err)
	{
		/* 在OLED上显示出来 */
		sprintf(buff, "%dC,%d%%", temp, hum);
		draw_string(buff, false, 40, 0);
	}
	else
	{
		/* 在OLED上显示出来 */
		draw_string("err      ", false, 40, 0);		
	}
}

/**********************************************************************
 * 函数名称： game1_task
 * 功能描述： 打砖块游戏主任务
 * 输入参数： params - 任务参数(未使用)
 * 输出参数： 无
 * 返 回 值： 无
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/09/08	     V1.0	  韦东山	      创建
 ***********************************************************************/
void game1_task(void *params)
{		    
	UBaseType_t freeNum;
	TaskHandle_t xTaskHandle;
	
	/* 获取LCD帧缓冲区指针和屏幕参数 */
	g_framebuffer = LCD_GetFrameBuffer(&g_xres, &g_yres, &g_bpp);
	
	/*------------------------------------*/

	/* 初始化绘图系统 */
	draw_init();
	draw_end();
	
	/* 初始化蜂鸣器(用于游戏音效) */
	buzzer_init();

	/* 初始化DHT11温湿度传感器 */
	DHT11_Init();
	
	/* 创建DHT11定时器,用于定期读取温湿度 */
	/* 定时器周期为2000ms,自动重载模式 */
	g_TimerDHT11 = xTimerCreate( "dht11_timer", 
							2000,
							pdTRUE,    // 自动重载
							NULL,
							DHT11Timer_Func);
	
	/* 启动DHT11定时器 */
	xTimerStart(g_TimerDHT11, portMAX_DELAY);

	/* 创建挡球板队列,队列长度为10,每个元素大小为input_data结构体 */
	g_xQueuePlatform = xQueueCreate(10, sizeof(struct input_data));
	
	/* 创建队列集,用于同时监听多个输入设备的队列 */
	/* 队列集大小 = 红外队列长度 + 旋转编码器队列长度 + MPU6050队列长度 */
	g_xQueueSetInput = xQueueCreateSet(IR_QUEUE_LEN + ROTARY_QUEUE_LEN + MPU6050_QUEUE_LEN);
	
	/* 获取各个输入设备的队列句柄 */
	g_xQueueIR = GetQueueIR();              // 红外遥控器队列
	g_xQueueRotary = GetQueueRotary();      // 旋转编码器队列
	g_xQueueMPU6050 = GetQueueMPU6050();    // MPU6050姿态传感器队列
	
	/* 将各个输入设备的队列添加到队列集中 */
	xQueueAddToSet(g_xQueueIR, g_xQueueSetInput);
	xQueueAddToSet(g_xQueueRotary, g_xQueueSetInput);
	xQueueAddToSet(g_xQueueMPU6050, g_xQueueSetInput);
	
	/* 创建MPU6050任务,用于读取姿态传感器数据 */
	xTaskCreate(MPU6050_Task, "MPU6050Task", 128, NULL, osPriorityNormal, NULL);
	
	/* 创建输入任务,用于处理多个输入设备的数据 */
	xTaskCreate(InputTask, "InputTask", 128, NULL, osPriorityNormal, NULL);
	
	/* 初始化挡球板移动状态为不移动 */
	uptMove = UPT_MOVE_NONE;
	
	/* 初始化小球位置(屏幕中间下方) */
	ball.x = g_xres / 2;
	ball.y = g_yres - 10;
	
	/* 初始化小球速度(向左上方移动) */
	ball.velX = -0.5;   // X方向速度(负数表示向左)
	ball.velY = -0.6;   // Y方向速度(负数表示向上)
	
	/* 为砖块数组分配内存 */
	/* BLOCK_COUNT = BLOCK_COLS * BLOCK_ROWS = 32 * 5 = 160个砖块 */
	blocks = pvPortMalloc(BLOCK_COUNT);
	
	/* 将所有砖块初始化为未被击中状态(0表示未击中) */
	memset(blocks, 0, BLOCK_COUNT);
	
	/* 初始化生命值(3条命) */
	lives = lives_origin = 3;
	
	/* 初始化得分 */
	score = 0;
	
	/* 初始化挡球板位置(屏幕中央) */
	platformX = (g_xres / 2) - (PLATFORM_WIDTH / 2);

	/* 创建挡球板任务,负责根据输入控制挡球板移动 */
	xTaskCreate(platform_task, "platform_task", 128, NULL, osPriorityNormal, NULL);

	/* 游戏主循环 */
	while (1)
	{
		/* 绘制游戏画面(更新小球、砖块、得分等) */
		game1_draw();
		
		/* 注释掉的代码:draw_end() - 可能用于刷新整个屏幕 */
		//draw_end();
		
		/* 注释掉的调试代码:用于检查任务堆栈使用情况 */
		//xTaskHandle = xTaskGetCurrentTaskHandle();
		//freeNum = uxTaskGetStackHighWaterMark(xTaskHandle);
		//printf("FreeStack of Task %s : %d\n\r", pcTaskGetName(xTaskHandle), freeNum);	
		
		/* 延时50ms,控制游戏刷新率(约20帧/秒) */
		vTaskDelay(50);
	}
}

static bool btnExit()
{
	
	vPortFree(blocks);
	if(lives == 255)
	{
		//game1_start();
	}
	else
	{
		//pwrmgr_setState(PWR_ACTIVE_DISPLAY, PWR_STATE_NONE);	
		//animation_start(display_load, ANIM_MOVE_OFF);
		vTaskDelete(NULL);
	}
	return true;
}

static bool btnRight()
{
	uptMove = UPT_MOVE_RIGHT;
	return false;
}

static bool btnLeft()
{
	uptMove = UPT_MOVE_LEFT;
	return false;
}

/**********************************************************************
 * 函数名称： game1_draw
 * 功能描述： 绘制游戏画面,包括小球、砖块、挡球板、得分、生命值等
 * 输入参数： 无
 * 输出参数： 无
 * 返 回 值： 无
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/09/08	     V1.0	  韦东山	      创建
 ***********************************************************************/
void game1_draw()
{
	/* 判断游戏是否结束(得分达到所有砖块数量或生命值溢出为255) */
	bool gameEnded = ((score >= BLOCK_COUNT) || (lives == 255));

	/* 保存当前挡球板X坐标 */
	byte platformXtmp = platformX;

	/* 静态变量,标记是否第一次绘制 */
	static bool first = 1;

	/* ========== 移动小球 ========== */
	
	/* 先隐藏小球(在旧位置清除) */
	draw_bitmap(ball.x, ball.y, clearImg, 2, 2, NOINVERT, 0);
	draw_flushArea(ball.x, ball.y, 2, 8);

	/* 注释掉的代码:绘制挡球板(已在platform_task中处理) */
	// Draw platform
	//draw_bitmap(platformX, g_yres - 8, platform, 12, 8, NOINVERT, 0);
	//draw_flushArea(platformX, g_yres - 8, 12, 8);
	
	/* 如果游戏未结束,则更新小球位置 */
	if(!gameEnded)
	{
		ball.x += ball.velX;  // X方向移动
		ball.y += ball.velY;  // Y方向移动
	}

	/* 标记是否发生砖块碰撞 */
	bool blockCollide = false;
	
	/* 保存当前小球坐标 */
	const float ballX = ball.x;
	const byte ballY = ball.y;

	/* ========== 砖块碰撞检测 ========== */
	byte idx = 0;  // 砖块索引
	
	// 砖块 0x07, 0x07, 0x07 占据3个字节 宽度3 高8
	// 砖块 3*8 横向间隔4 纵向间隔4

	/* 遍历所有列(32列) */
	LOOP(BLOCK_COLS, x)
	{
		/* 遍历所有行(5行) */
		LOOP(BLOCK_ROWS, y)
		{
			/* 判断该砖块是否未被击中 且 小球与该砖块发生碰撞 */
			/* 砖块位置: x*4为X坐标, (y*4)+8为Y坐标 */
			/* 砖块尺寸: 4x4像素 */
			if(!blocks[idx] && 
			   ballX >= x * 4 && ballX < (x * 4) + 4 && 
			   ballY >= (y * 4) + 8 && ballY < (y * 4) + 8 + 4)
			{
				/* 发出碰撞音效(2000Hz, 持续100ms) */
				buzzer_buzz(2000, 100);
				
				/* 注释掉的LED闪烁代码 */
				// led_flash(LED_GREEN, 50, 255); // 100ask todo
				
				/* 标记该砖块已被击中 */
				blocks[idx] = true;

				/* 隐藏被击中的砖块 */
				draw_bitmap(x * 4, (y * 4) + 8, clearImg, 3, 8, NOINVERT, 0);                
				draw_flushArea(x * 4, (y * 4) + 8, 3, 8);
				
				/* 标记发生了砖块碰撞 */
				blockCollide = true;
				
				/* 得分加1 */
				score++;
			}
			idx++;  // 移动到下一个砖块
		}
	}

	/* ========== 侧边墙壁碰撞检测 ========== */
	
	/* 检测右侧墙壁碰撞 */
	if(ballX > g_xres - 2)
	{
		/* 如果X坐标溢出(>240),则回到左边 */
		if(ballX > 240)
			ball.x = 0;		
		else
			ball.x = g_xres - 2;  // 否则限制在右边界
			
		/* X方向速度反转 */
		ball.velX = -ball.velX;		
	}
	
	/* 检测左侧墙壁碰撞 */
	if(ballX < 0)
	{
		ball.x = 0;           // 限制在左边界
		ball.velX = -ball.velX;  // X方向速度反转
	}
	
	/* ========== 挡球板碰撞检测 ========== */
	bool platformCollision = false;
	
	/* 判断小球是否与挡球板发生碰撞 */
	/* 条件: 游戏未结束 且 小球在挡球板高度 且 小球在挡球板宽度范围内 */
	if(!gameEnded && 
	   ballY >= g_yres - PLATFORM_HEIGHT - 2 && ballY < 240 && 
	   ballX >= platformX && ballX <= platformX + PLATFORM_WIDTH)
	{
		platformCollision = true;
		
		/* 发出碰撞音效(5000Hz, 持续200ms) */
		buzzer_buzz(5000, 200);
		
		/* 将小球位置调整到挡球板上方 */
		ball.y = g_yres - PLATFORM_HEIGHT - 2;
		
		/* 如果Y方向速度向下,则反转为向上 */
		if(ball.velY > 0)
			ball.velY = -ball.velY;
			
		/* 随机改变X方向速度(-1.0到1.0之间) */
		/* 这样可以增加游戏的不可预测性和趣味性 */
		ball.velX = ((float)rand() / (RAND_MAX / 2)) - 1; // -1.0 to 1.0
	}
	
	/* ========== 顶部/底部墙壁碰撞检测 ========== */
	
	/* 判断小球是否碰到顶部或底部 */
	if(!gameEnded && !platformCollision && 
	   (ballY > g_yres - 2 || blockCollide))
	{
		/* 如果Y坐标溢出(>240),说明碰到顶部 */
		if(ballY > 240)
		{
			/* 发出音效(2500Hz, 持续200ms) */
			buzzer_buzz(2500, 200);
			ball.y = 0;  // 重置到顶部
		}
		/* 如果不是砖块碰撞,说明球掉到底部(未被挡住) */
		else if(!blockCollide)
		{
			/* 发出失败音效(2000Hz, 持续200ms) */
			buzzer_buzz(2000, 200);
			ball.y = g_yres - 1;  // 重置到底部
			lives--;  // 生命值减1
		}
		
		/* Y方向速度反转 */
		ball.velY *= -1;
	}
	
	/* ========== 绘制小球(在新位置) ========== */
	draw_bitmap(ball.x, ball.y, ballImg, 2, 2, NOINVERT, 0);
	draw_flushArea(ball.x, ball.y, 2, 8);

	/* 注释掉的代码:绘制挡球板 */
	// Draw platform
	//draw_bitmap(platformX, g_yres - 8, platform, 12, 8, NOINVERT, 0);
	//draw_flushArea(platformX, g_yres - 8, 12, 8);

	/* ========== 第一次绘制时,显示所有砖块 ========== */
	if (first)
	{
		first = 0;  // 清除首次标志
		
		/* 绘制所有未被击中的砖块 */
		idx = 0;
		LOOP(BLOCK_COLS, x)
		{
			LOOP(BLOCK_ROWS, y)
			{
				/* 如果该砖块未被击中,则绘制 */
				if(!blocks[idx])
				{
					draw_bitmap(x * 4, (y * 4) + 8, block, 3, 8, NOINVERT, 0);
					draw_flushArea(x * 4, (y * 4) + 8, 3, 8);                
				}
				idx++;
			}
		}
	}

	/* ========== 绘制得分 ========== */
	char buff[6];
	sprintf_P(buff, PSTR("%u"), score);  // 将得分转为字符串
	draw_string(buff, false, 0, 0);      // 在左上角显示得分

	/* ========== 绘制生命值 ========== */
	/* lives != 255 表示游戏未结束(lives减到-1时会溢出为255) */
	if(lives != 255)
	{
		/* 绘制所有生命图标 */
		LOOP(lives_origin, i)
		{
			/* 如果当前生命值大于i,显示完整的生命图标 */
			if (i < lives)
				draw_bitmap((g_xres - (3*8)) + (8*i), 1, livesImg, 7, 8, NOINVERT, 0);
			/* 否则显示空白(表示已失去的生命) */
			else
				draw_bitmap((g_xres - (3*8)) + (8*i), 1, clearImg, 7, 8, NOINVERT, 0);
				
			/* 刷新该生命图标区域 */
			draw_flushArea((g_xres - (3*8)) + (8*i), 1, 7, 8);    
		}
	}   

	
	/* ========== 游戏结束画面 ========== */
	
	/* 击破所有砖块,显示胜利信息 */
	if(score >= BLOCK_COUNT)
		draw_string_P(PSTR(STR_WIN), false, 50, 32);

	/* 生命值为255(溢出),显示游戏结束信息 */
	if(lives == 255)
		draw_string_P(PSTR(STR_GAMEOVER), false, 34, 32);
}

