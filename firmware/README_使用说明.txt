==================================================
f103_car_motion — STM32F103C8T6 智能小车运动控制工程
==================================================

一、硬件平台与引脚映射（对应底板原理图 ZR_Anduio_EVK.SchDoc）
- 主控芯片：STM32F103C8T6（外部 8 MHz 晶振，72 MHz 主频，已开启 SWD）
- 右电机（A路，OUT1/OUT2 -> 电机右）：
    PWMA = PB8（TIM4_CH3，10 kHz PWM，占空比 0~100）
    IN1  = PB12（GPIO 输出）
    IN2  = PB13（GPIO 输出）
- 左电机（B路，OUT3/OUT4 -> 电机左）：
    PWMB = PB9（TIM4_CH4，10 kHz PWM，占空比 0~100）
    IN3  = PB14（GPIO 输出）
    IN4  = PB15（GPIO 输出）
- 调试串口：USART1（PA9=TX, PA10=RX, 115200-8-N-1，打印当前运动状态）
- 状态灯：PC13（板载 LED，低电平点亮）

二、两种使用方式
方式 1（直接烧录，免装 IDE）：
  直接使用包内已编译好的固件（0 错误 0 警告）：
  f103_car_motion\STM32CubeIDE\Debug\f103_car_motion.hex
  用 FlyMcu（串口 ISP）或 ST-Link / STM32CubeProgrammer 烧录即可。

方式 2（用 STM32CubeIDE 打开修改与重编译）：
  1. 将压缩包解压到【纯英文无空格路径】（例如 D:\STM32_Projects\）。
  2. 打开 STM32CubeIDE -> File(文件) -> Import(导入)
     -> General(常规) -> Existing Projects into Workspace(现有项目到工作空间中)
     -> 目录选择：f103_car_motion\STM32CubeIDE
     -> 勾选 f103_car_motion -> Finish(完成)。
  3. 点小锤子图标（Build / Ctrl+B）即可重新编译生成 .elf 与 .hex。

三、快速修改动作与防反转说明
- 打开 Src\main.c：
    #define CAR_DEMO_MODE   1   // 0=仅基础前进；1=前进->右转->前进->后退->左转->停止循环
    #define CAR_BASE_SPEED  60U // 默认速度（占空比 0~100）
- 如果实车某侧轮子装反了（发前进指令却反转），无需拆线：
  打开 Inc\motor.h，将对应宏从 0 改为 1 后重新编译即可：
    #define RIGHT_MOTOR_INVERT  0
    #define LEFT_MOTOR_INVERT   0

四、安全提示
  首次通电测试建议将小车架空（轮子离地），程序默认上电安全等待 2 秒后再启动电机。
