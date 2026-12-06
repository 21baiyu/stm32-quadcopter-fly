# stm32-quadcopter-fly

自研四轴飞行器完整工程：**STM32F411 飞控 + 双 ESP32-S3（机载桥接 / 手持遥控器）**，含 Bootloader IAP 升级、ESP-NOW 无线链路、LVGL 遥控界面。

An STM32F411-based quadcopter firmware with two ESP32-S3 boards: one on the aircraft as an ESP-NOW-to-UART bridge, one in the handheld remoter driving an LVGL UI. Includes a custom IAP bootloader, a lightweight ATKP serial protocol, quaternion attitude estimation and cascaded PID control.

> 仓库只包含源码与工程文件，`build/`、`managed_components/`、Keil `OBJ/` 等编译产物未提交，克隆后需自行编译（见「编译与烧录」）。

---

## 系统架构

```mermaid
flowchart LR
    subgraph RC["remoter-esp32s3 / 手持遥控器"]
        JOY["双摇杆 ADC"] --> UI
        KEY["按键 · 蜂鸣器"] --> UI
        UI["LVGL 界面<br/>摇杆校准 · 遥测 · 图传"] --> LINK["fc_link<br/>20ms 控制帧"]
    end

    subgraph AIR["四轴本体"]
        S3["bridge-esp32s3<br/>ESP-NOW ↔ UART 桥接"]
        F411["flight-controller-f411<br/>FreeRTOS 飞控"]
        BL["bootloader-f411<br/>IAP 升级"]
        S3 -- "UART 1Mbps · ATKP" --> F411
        F411 -- "遥测 A5 5A 帧" --> S3
        BL -. "上电先运行，校验后跳转 APP" .-> F411
    end

    LINK == "ESP-NOW 2.4GHz" ==> S3
    S3 == "遥测回传" ==> LINK
```

| 环节 | 链路 | 协议 / 参数 |
| --- | --- | --- |
| 遥控器 ↔ 机载 ESP32-S3 | ESP-NOW 无线 | 控制帧 `[0x01][len][17B payload][pair][sum]`，20ms 周期 |
| 机载 ESP32-S3 ↔ STM32F411 | UART 1 Mbps（GPIO2/45 ↔ PA3/PA2） | 下行 ATKP `AA AF`，上行遥测 `A5 5A` |
| STM32F411 | 板载外设 | SPI/I²C 传感器、PWM 电机、WS2812 灯环 |

## 目录结构

```
├── flight-controller-f411/     # 飞控固件（STM32F411，Keil MDK 工程）
│   ├── FLIGHT/                 # 姿态融合、PID、状态估计、电机混控
│   ├── COMMUNICATE/            # ATKP 协议、遥控指令解析、USB 链路、日志
│   ├── HARDWARE/               # ICM20602 / MPU6500 / SPL06 / VL53L1X / WS2812 / SPI / UART
│   ├── COMMON/                 # 数学库、二阶巴特沃斯滤波器
│   ├── FreeRTOS/  DSP_Lib/     # FreeRTOS 内核、CMSIS-DSP
│   ├── prebuilt/               # 预编译固件
│   └── USER/main.c             # 任务创建与初始化入口
├── bootloader-f411/            # IAP Bootloader（Keil MDK 工程）
│   └── prebuilt/Bootloader_F411_V1.2_编译.hex
├── bridge-esp32s3/             # 机载 ESP32-S3 桥接固件（ESP-IDF）
│   ├── main/wifi.c             # ESP-NOW 收发、配对、限速
│   ├── main/fc_bridge.c        # 控制帧 ↔ ATKP 换算、遥测回传
│   ├── main/atkp.c             # ATKP 组帧 / 校验
│   └── main/camera.c           # 摄像头推流（可选）
└── remoter-esp32s3/            # 手持遥控器固件（ESP-IDF + LVGL）
    ├── main/ui.c               # 菜单 / 摇杆校准 / 遥测 / 图传页面
    ├── main/fc_link.c          # 与机载桥接的 ESP-NOW 链路、在线检测
    ├── main/adc.c key.c beep.c # 摇杆采集、按键、蜂鸣提示
    └── main/lv_font_*.c        # 中文字库
```

## 硬件清单

| 部件 | 型号 | 说明 |
| --- | --- | --- |
| 飞控主控 | STM32F411CEU6 | 100MHz，运行 FreeRTOS |
| 机载通信 | ESP32-S3 | ESP-NOW 收发 + 与飞控串口桥接，兼电源自锁 |
| 遥控器 | ESP32-S3 + SPI LCD | LVGL 界面、双摇杆 ADC、按键、蜂鸣器 |
| 姿态传感器 | ICM20602（SPI）/ MPU6500 | 陀螺仪 + 加速度计 |
| 气压计 | SPL06（SPI），兼容 BMP280 | 定高 |
| 测距 | VL53L1X / VL53L0X | 低空定高、避障辅助 |
| 灯光 | WS2812 灯环 | 飞行状态指示 |
| 其他 | NRF24L01（驱动保留）、USB CDC | 备用链路 / 调参串口 |

## 功能与实现要点

**飞行控制（STM32F411）**
- 四元数姿态解算（`sensfusion6.c`）输出欧拉角，配合二阶巴特沃斯低通滤波抑制传感器噪声
- 串级 PID：姿态环（角速度 / 角度）+ 位置环（定高、水平），参数支持在线配置
- 状态机与保护：解锁 / 上锁、起飞、降落、急停、翻转（flip）、低压保护
- 定高融合气压计与激光测距，光流定点模块预留（`optical_flow.c`）
- FreeRTOS 多任务划分：`SENSORS`、`STABILIZER`、`ATKP_TX/RX_ANL`、`RADIOLINK`、`PWRMGNT` 等按优先级调度，把飞行控制与通信解耦

**通信链路**
- 自定义 ATKP 串口协议：`帧头2 + msgID1 + dataLen1 + data[dataLen] + 校验1`，帧头 `AA AF`，校验为逐字节累加和
- ESP-NOW 控制帧带配对号（`FC_PAIR_ID`），配对不符直接丢弃，避免同场多机串控
- 控制帧字段：油门、偏航/俯仰/横滚、微调、解锁位、飞行模式（悬停/定高/手动）、无头模式、速度档、激光开关、帧序号
- 遥控器 20ms 周期发帧，500ms 未收到遥测即判定链路断开

**Bootloader 与升级**
- 自研 IAP Bootloader，独立固件区 + 跳转校验，支持串口升级
- 上电检测 `PA0`（接 ESP32 的硬件流控线）电平判定是否停在升级模式
- `bootloader-f411/prebuilt/` 内附已编译 hex，可直接烧录

**遥控器（ESP32-S3 + LVGL）**
- 菜单式界面：开机动画、主飞行页、摇杆校准、遥测（陀螺仪原始值、气压、帧率）、图传页
- 双摇杆 ADC 采样 + 死区处理；按键完成解锁、起飞、降落、急停
- 蜂鸣器与双色 LED 状态提示（红灯运行、蓝灯链路）

## 编译与烧录

**飞控 / Bootloader（Keil MDK 5 + ARMCC）**

1. 打开 `flight-controller-f411/USER/Firmware_F411.uvprojx`（Bootloader 为 `bootloader-f411/USER/Bootloader_F411.uvprojx`）
2. 确认 Device 为 `STM32F411CE`，编译后烧录
3. 首次上板先烧 Bootloader，再烧 APP；也可直接用 `bootloader-f411/prebuilt/` 里的 hex

**ESP32-S3 两个工程（ESP-IDF v5.x）**

```bash
cd bridge-esp32s3          # 或 remoter-esp32s3
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```

- `managed_components/`（LVGL 等）由 `idf_component.yml` 自动拉取，首次编译需联网
- `sdkconfig` 是本机配置，未提交；执行 `idf.py menuconfig` 会重新生成

## 注意事项

- 电机上电前务必拆桨调试，先在地面台架验证姿态解算方向与 PID 参数
- 遥控器与机载桥接的 `FC_PAIR_ID` 必须一致，否则控制帧会被丢弃
- ESP32 的 `GPIO41`（硬件流控）必须上电拉低，否则 STM32 侧 DMA 发送会被永久暂停

## License

MIT，见 [LICENSE](LICENSE)。
