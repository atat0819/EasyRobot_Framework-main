# 英雄云台

|   电机    |  ID   |  闭环方式  | can  |  位置   |
| :-----: | :---: | :----: | :--: | :---: |
| LK4010  | 0x141 | 角度速度双环 | can2 | pitch |
| LK4010  | 0x142 | 角度速度双环 | can1 |  yaw  |
| Dji3508 | 0x201 | 角度速度双环 | can1 |  拨弹轮  |
| Dji3508 | 0x202 |  速度单环  | can1 |  拨弹轮  |
| Dji3508 | 0x203 |  速度单环  | can1 |  拨弹轮  |
| Dji3508 | 0x204 |  速度单环  | can1 |  拨弹轮  |

板间通信：can2

底盘与云台都是A板
can的Prescaler是3，Time Quanta in Bit Segment 1 是13，Time Quanta in Bit Segment 2 是1，开启两个接收中断
另一个can2配置与can1一样

uart1用来接收遥控器，波特率100000，9Bits，Even，停止位：1
uart8用来接收HI14陀螺仪（不是HI12），波特率256000，8Bits，Parity：None，停止位：1
uart6用来看vofa曲线，115200，8Bits，None，1
uart3和uart7我也开了，但是在程序中没有用到
所有uart都开了DMA接收中断，Normal模式

开了一个TIM6定时器，为了让github里的库不报错（用于状态检测）
使用TIM14作为freertos的ticks，freertos的堆大小：32768.cubemx没有创建任务，（我是自己手动在keil手动创建）

时钟数手动修改的有：Input frequency：12.
HCLK：180

NVIC：
![alt text](image-1.png)

需要手动更改的引脚
![alt text](image-2.png)
![alt text](image-3.png)
![alt text](image-4.png)


# 底盘

|   电机    |  ID   | 闭环方式 | can  | 位置  |
| :-----: | :---: | :--: | :--: | :-: |
| Dji3508 | 0x201 | 速度单环 | can1 | 底盘  |
| Dji3508 | 0x202 | 速度单环 | can1 | 底盘  |
| Dji3508 | 0x203 | 速度单环 | can1 | 底盘  |
| Dji3508 | 0x204 | 速度单环 | can1 | 底盘  |

板间通信：can2

底盘与云台都是A板
can的Prescaler是3，Time Quanta in Bit Segment 1 是13，Time Quanta in Bit Segment 2 是1，开启两个接收中断
另一个can2配置与can1一样

uart1用来接收遥控器，波特率100000，9Bits，Even，停止位：1
uart8用来看vofa曲线，115200，8Bits，None，1
uart3和uart6我也开了，但是在程序中没有用到
所有uart都开了DMA接收中断，Normal模式

开了一个TIM6定时器，为了让github里的库不报错（用于状态检测）
使用TIM14作为freertos的ticks，freertos的堆大小：32768.cubemx没有创建任务，（我是自己手动在keil手动创建）

时钟数手动修改的有：Input frequency：12.
HCLK：180

![alt text](image-5.png)
需要手动更改的引脚
![alt text](image-6.png)
![alt text](image-7.png)
![alt text](image-8.png)