# UWB Ranging Firmware — STM32F103CBT6 + DWM3000

NJU 版 UWB 测距固件。标签通过 SPI 直驱 DWM3000 执行 4 帧 DS-TWR，锚点被动应答。
同一源码树产出两个固件：标签（TAG）和锚点（ANCHOR）。

## 硬件

- MCU: STM32F103CBT6 (Cortex-M3, 72MHz, 128KB Flash, 20KB SRAM)
- UWB: DWM3000TR13 (Qorvo DW3110) via SPI1
- 晶振: 8MHz HSE
- EEPROM: AT24C64 (I2C1, 0x50)
- 调试: ST-Link SWD (PA13/PA14)

## 快速开始

### 编译
```bash
make TAG=y -j4       # 标签固件
make ANCHOR=y -j4     # 锚点固件
```

### 烧录
```bash
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \
  -c "program build/uwb_tag.elf verify reset exit"
```

### 串口输出 (标签 USART2, PA2, 115200 8N1)
```
=== UWB Firmware v1.0 ===
Role: TAG (M1)
DWM3000 DEV_ID: 0xDECA3000
DWM3000 configured: CH5
Tag: Ready
$DIST,M1,S1,2.47
$DIST,M1,S2,3.85
$DIST,M1,S3,2.10
$DIST,M1,S4,4.52
```

## 目录结构

```
stm32_uwb_ranging/
├── Core/                  # HAL 初始化 (main.c, main.h)
├── Drivers/UWB/           # DWM3000 驱动层
│   ├── dw3000_port.*      # SPI/GPIO/延时/临界区 适配
│   ├── deca_port.c        # Qorvo 驱动平台桥接
│   ├── uwb_radio.*        # DWM3000 初始化 & 信道配置
│   ├── uwb_twr.*          # DS-TWR 状态机 (标签6态 / 锚点3态)
│   ├── uwb_protocol.h     # 帧格式 & 时间戳编解码
│   └── dw3000_driver/     # Qorvo DW3xxx 驱动 (stub, 待替换官方SDK)
├── Application/           # 应用层
│   ├── led_manager.*      # LED 非阻塞闪烁控制
│   └── config_store.*     # AT24C64 EEPROM 读写 + CRC32
├── tag/                   # 标签固件入口
├── anchor/                # 锚点固件入口
└── shared/                # 共享配置 (引脚定义, UWB参数)
```

## 测距协议

4 帧 DS-TWR (Double-Sided Two-Way Ranging)，标签计算距离：

```
Tag                            Anchor
  │──── Poll (0x21) ──────────→│
  │←─── Response (0x10) ──────│
  │──── Final (0x23) ─────────→│  (含标签3个时间戳)
  │←─── Report (0x24) ────────│  (含锚点3个时间戳)
  │
  ├─ 计算 ToF → distance → 输出 $DIST
```

## LED 指示

| LED | 标签 | 锚点 |
|-----|------|------|
| LED601 (红) | MCU电源 - 常亮 | MCU电源 - 常亮 |
| LED602 (绿) | 运行 - 500ms心跳 | 运行 - 1s心跳 |
| LED603 (绿) | UWB通信 - 测距成功闪 | UWB通信 - 应答闪 |
| LED604 (绿) | 测距状态 - 4锚点完成闪 | 测距状态 - 收到请求闪 |
| LED605 (红) | UWB电源 - 常亮 | UWB电源 - 常亮 |

## Qorvo 驱动集成

当前使用 stub 驱动 (可编译但无实际 RF 功能)。
集成官方 SDK 步骤：

1. 替换 `Drivers/UWB/dw3000_driver/` 为官方 `decawave-uwb-dw3000-c`
2. 更新 Makefile `UWB_SRC` 指向实际源文件
3. 在 `uwb_radio.c` 中取消注释 `dwt_initialise(DWT_LOADUCODE)` 调用
4. 无需修改 `deca_port.c` — 已实现正确 SPI 合约

## 验证步骤

1. SWD 烧录 + LED心跳
2. USART2 输出 Boot 消息
3. EEPROM 读写测试
4. 读取 DWM3000 DEV_ID (0xDECA3000)
5. 1对1 测距 (标签 + 1锚点)
6. 超时恢复测试
7. 天线延时校准
8. 4锚点轮询
