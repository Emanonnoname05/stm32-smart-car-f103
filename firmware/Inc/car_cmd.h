#ifndef CAR_CMD_H
#define CAR_CMD_H

#include <stdint.h>

/*
 * 双串口统一指令集（不区分大小写，同时支持 USART1 USB 与 USART2 蓝牙）：
 *   A     -> 切换自动循迹模式 (AUTO_TRACK)
 *   M     -> 切换手动控制模式 (MANUAL) 并停车
 *   W / F -> 手动前进（若在自动模式会自动切入手动）
 *   X / B -> 手动后退
 *   L     -> 手动左转
 *   R     -> 手动右转
 *   S / 0 -> 紧急停车并切手动待命
 *   U     -> 一键原地 180° 掉头寻线（正转切反转一圈）
 *   O     -> 切换避障功能开/关 (ON / OFF)
 *   + / - -> 手动速度加减 10% (30%~90%)
 *   1 ~ 9 -> 手动速度快速选档 (35%~95%)
 *   ?     -> 立即查询并上报当前状态
 */

void CarCmd_Init(void);
int CarCmd_Pop(uint8_t *out_ch);
void CarCmd_SendString(const char *str);

#endif /* CAR_CMD_H */
