# STM32F103 智能小车控制系统 (stm32-smart-car-f103)

基于 **STM32F103C8T6**（HAL 库 + STM32CubeIDE）与 **PyQt6 上位机** 的智能小车完整工程，支持 **渐进差速循迹、盲区直行穿越、非阻塞超声波避障、180° 软启动掉头、双串口（USB + 蓝牙）手动/自动无缝切换**。

## 目录结构

```text
stm32-smart-car-f103/
├── firmware/                  # STM32CubeIDE 完整固件工程 (f103_car_motion)
│   ├── Inc/                   # 头文件 (motor/track/ultrasonic/avoid/car_cmd)
│   ├── Src/                   # 驱动与主状态机源码
│   ├── Drivers/               # STM32F1xx HAL & CMSIS 驱动
│   └── STM32CubeIDE/          # CubeIDE 工程配置与链接脚本
├── qt_controller/             # PyQt6 桌面控制上位机
│   ├── car_qt_controller.py   # 实时遥测看板 + 无线/有线控车界面
│   ├── run_qt_controller.bat  # Windows 启动脚本
│   └── requirements.txt       # Python 依赖
└── releases/
    └── f103_car_motion.hex    # 已编译校验的最新固件镜像 (0 错误 0 警告)
```

## 核心特性

1. **100 Hz 丝滑渐进差速循迹**（`Inc/track.h`、`Src/track.c`）
   - 双层方向记忆（`s_last_dir` + `s_last_turn_dir`）配合 `650 ms` 盲区稳速直行穿越，解决细黑线滑入 3 路探头间距盲区时急停的问题。
   - 侧探头按持续压线时长渐进差速（短触轻修 → 线性渐变 → 急弯轴转），并加入每周期 `±6%` PWM 斜坡平滑。
   - 弯道进入盲区前 `180 ms` 维持前进差速不反转，连续丢线 `3.5 s` 自动安全停车。
2. **整车级静摩擦起步助推**（`Inc/motor.h`、`Src/motor.c`）
   - 仅在整车完全静止启动瞬间触发 `25 ms / 72%` 共享助推窗口，避免行进中单轮减速归零再恢复时误触发猛踹。
3. **5 阶段非阻塞超声波避障与 180° 软启动掉头**（`Inc/avoid.h`、`Src/avoid.c`、`Src/ultrasonic.c`）
   - `TIM1` 1 µs 脉宽测距 + 短超时防阻塞；连续 2 次 `< 22 cm` 触发 `短停 → 右转离轨 → 斜前越障 → 左转回正 → 弧线寻线回轨`。
   - 原地 180° 掉头加入 `180 ms` 软启动斜坡（`45% → 65%`），降低瞬间峰值电流防止电池跌压导致蓝牙重启断联。
4. **双串口中断收发 + 无阻塞遥测**（`Src/car_cmd.c`、`Src/main.c`）
   - `USART1`（USB `115200`）与 `USART2`（蓝牙 `9600`）共用 32 字节环形接收缓冲与中断发送，随时可打断自动/避障/掉头状态。
   - 每 `200 ms` 广播标准化遥测：`MODE=... | TRACK=... | DIST=... | AVOID=... | SPD=... | TRIM=... | ENC=...`。

## 硬件引脚速查（ZR_Anduio_EVK 底板）

| 外设模块 | 引脚分配 | 说明 |
| :--- | :--- | :--- |
| 电机驱动 (`TIM4` 10 kHz) | `PB8` (PWMA), `PB9` (PWMB), `PB12~PB15` (方向) | `LEFT/RIGHT_INVERT=1`, `SWAP_LEFT_RIGHT_MOTORS=1` |
| 3 路红外循迹 | `PA4` (左), `PA5` (中), `PB1` (右) | 黑线高电平有效 |
| HC-SR04 超声波 | `PA11` (TRIG), `PA12` (ECHO, 下拉) | `< 22 cm` 连续 2 次触发绕障 |
| 双串口通信 | `PA9/PA10` (`USART1`), `PA2/PA3` (`USART2`) | USB `115200` / 蓝牙 `9600` |
| 独立按键（低电平有效） | `SW1=PB5`, `SW2=PA8`, `SW3=PB0` | 自动/手动切换、180° 掉头、避障开关 |
| 状态指示灯（低电平亮） | `PC13` | 手动常亮 / 自动+避障慢闪 / 纯循迹双闪 / 避障快闪 / 掉头爆闪 |

## 控制指令表（不区分大小写）

| 指令 | 功能 | 指令 | 功能 |
| :---: | :--- | :---: | :--- |
| `A` | 切回自动循迹 | `M` / `S` | 切手动并停车 |
| `W` / `F` | 手动前进 | `X` / `B` | 手动后退 |
| `L` | 手动左转 | `R` | 手动右转 |
| `U` | 180° 原地掉头寻线 | `O` | 切换避障 ON / OFF |
| `+` / `-` | 手动速度 ±10% | `[` / `]` | 左右轮平衡微调 |
| `?` | 查询当前遥测状态 | `1`~`9` | 快速设定手动档位 |

## 运行与烧录

- **Qt 上位机**：
  ```bash
  cd qt_controller
  pip install -r requirements.txt
  python car_qt_controller.py
  ```
  连接蓝牙传出串口（波特率 `9600`）或 USB 串口（波特率 `115200`）即可实时监控与控车。
- **固件烧录**：
  1. 核心板独立连接 USB 转 TTL（`5V→5V`, `GND→GND`, `TXD→PA10`, `RXD→PA9`），`BOOT0=1` 后按 `RESET`。
  2. 使用 STM32CubeProgrammer（`115200`, Even 偶校验）将 `releases/f103_car_motion.hex` 写入 `0x08000000`。
  3. 断电拔线，将 `BOOT0` 拨回 `0`，插回底板运行。
