# h743-v2-kang：板级理解 + 驱动复现

> 板级目标：以 `boards/micoair/h743-v2`（官方，不动）为参考答案，**读懂**板级支持包，建立 PX4 分层地图（NuttX 内核 ↔ 平台层 ↔ 板级 BSP ↔ 驱动 ↔ 控制模块）。
> 复现目标：**驱动层与控制层**（见下文"驱动复现"）——完整复现循环只在那一层跑。
> 编译目标：`make micoair_h743-v2-kang_default`
> 配套文档：`教程/第3章-板级配置/`、`教程/第4章-启动流程/`

---

## 红线（违反 = 返工或变砖）

1. **`firmware.prototype` 的 `board_id: 1179` 不能改** —— bootloader 靠它校验固件，改了烧不进去
2. **`nuttx-config/scripts/script.ld` 不能动** —— 内存布局，改错直接不启动
3. **官方目录 `boards/micoair/h743-v2/` 永远不动** —— 它是参考答案和回滚路径

---

## 工具链要求（踩过的坑）

编译必须用 **`/usr/bin` 的 GCC 10.3.1**（`arm-none-eabi-g++ --version` 确认），不要用 `/opt/gcc-arm-none-eabi-9-2020-q2-update` 的 9.3.1：

- 同一份源码，9.3.1 编出的固件比 10.3.1 大 ~18KB，会直接撑爆 FLASH（链接报 `region 'FLASH' overflowed`）
- 官方构建目录用的是 /usr/bin 工具链（见其 CMake 缓存）
- 如果 PATH 里 /opt 排在 /usr/bin 前面（当前就是这个状态），新配置的构建会选中 9.3.1

规避方式：编译时显式指定 PATH 或把 /opt 条目从 PATH 去掉：

```bash
PATH=/usr/bin:$PATH make micoair_h743-v2-kang_default
```

---

## 板子名 ≠ 目录名（踩过的坑）

`make` 目标里的 `micoair_h743-v2-kang` 是**板子名**，不是目录——磁盘上没有 `boards/micoair_h743-v2-kang/` 这种路径是正常的。

构建系统（cmake/px4_config.cmake）扫描 `.px4board` 时把路径拆成三段，再拼接：

```
boards/micoair/h743-v2-kang/default.px4board
      └─vendor─┘ └──model──┘ └─label─┘
```

| 概念 | 值 |
|------|-----|
| 目录 | `boards/micoair/h743-v2-kang/`（vendor/model 嵌套） |
| 板子名 PX4_BOARD | `micoair_h743-v2-kang`（VENDOR_MODEL 拼接） |
| make 目标 | `micoair_h743-v2-kang_default`（板子名_label） |
| 编译宏 | `CONFIG_ARCH_BOARD_MICOAIR_H743_V2_KANG`（大写、-换_） |

另外：`make` 必须在 `~/PX4-Autopilot` 下跑（靠它的 Makefile 解析目标名），在文档仓库下会报"没有规则可制作目标"。

---

## 文件分两类

### 照抄（永远不动）

| 文件 | 为什么照抄 |
|------|-----------|
| `firmware.prototype` | board_id 校验（红线 1） |
| `nuttx-config/` 全部 | NuttX 平台配置：内核 defconfig、内存布局、DMA 映射，不属于"板级源码"。**唯一例外**：复制板子目录后，`nsh/defconfig` 和 `bootloader/defconfig` 里的 `CONFIG_ARCH_BOARD_CUSTOM_DIR` 必须改成指向自己的目录（已改好，见 git 历史） |
| `bootloader.px4board` | 只在编译 bootloader 时用，本目录不重编 bootloader |
| `extras/` | 预编译 bootloader 固件 |
| `src/bootloader_main.c` | 同上，bootloader 专用 |

### 理解对象（理解清单，逐个勾掉）

| 顺序 | 文件 | 教程章节 | 理解要点 | 状态 |
|------|------|---------|---------|------|
| 1 | `src/board_config.h` | 3.1 | 平台对板子的全部索取：LED/串口/ADC 引脚、PWM 通道数、板级函数声明。注意 `SPI_BUS_MAX_BUS_ITEMS` 默认值 6 来自 `board_common.h`，不是本文件定义的 | ✅ |
| 2 | `src/hw_config.h` | 3.2 | 只服务 bootloader，default 固件不编译它 | ⬜ |
| 3 | `src/init.c` | 3.6 | 启动顺序：内核入口 `stm32_boardinitialize` → SPI CS → USB console → SDIO。USB 不先初始化就没有 nsh | ⬜ |
| 4 | `src/led.c` | 3.9 | 四个 `led_*` 被 drivers__led 库无条件引用；LED 状态机与系统指示复用 | ⬜ |
| 5 | `src/usb.c` | 3.8 | USB 虚拟串口的板级初始化；`stm32_usbsuspend` 被 NuttX USB 栈引用 | ⬜ |
| 6 | `src/spi.cpp` | 3.3 | 总线表 = 驱动拿硬件的唯一通道；BMI088 靠 SPI2 注册 | ⬜ |
| 7 | `src/i2c.cpp` | 3.4 | I2C 版总线表；SPL06/QMC5883L 挂在上面 | ⬜ |
| 8 | `src/timer_config.cpp` | 3.5 | PWM/DSHOT 通道映射 = 控制输出的最终落点；通道表必须整张有效（constexpr_assert，空桩会撞它） | ⬜ |
| 9 | `src/sdio.c` | 3.7 | SD 卡初始化；全仓唯一调用者是 init.c | ⬜ |
| 10 | `src/CMakeLists.txt` | 3.10 | 哪些文件无条件编译、链接哪些库（删文件前先看这里） | ⬜ |
| 11 | `init/` 三个脚本 | 4.3/4.4 | 上电自动启动传感器 | ⬜ |
| 12 | `default.px4board` | — | 模块清单裁剪（固件食谱） | ✅ |

> 完成标准：走完一轮理解循环，能说清"这个文件对外提供什么、为什么删不掉"。

---

## 板级理解循环

```
1. 清空该文件（删到只剩 include）
2. 编译 → 看报错 —— 报错会告诉你"这个文件必须对外提供什么"
3. diff 官方实现，读懂官方怎么写、为什么这么写
4. 恢复官方内容 —— 理解循环不写最小实现、不逐个烧录验证
5. 完成 → 回上面勾掉一格
```

```bash
diff -u boards/micoair/h743-v2/src/spi.cpp boards/micoair/h743-v2-kang/src/spi.cpp
```

> 注意：清空文件会导致链接报错。这是**好事**——报错列表就是这个文件对外的全部职责，也是板级分层的活地图。
> 完整复现循环（清空 → 从 0 写最小实现 → 编译烧写 → 看验证信号）留给驱动层与控制层。

---

## 当前构建范围（驱动裁剪）

为"只复现 IMU + LED"阶段瘦身，default.px4board 里 `[驱动裁剪]` 标记的 12 处驱动已注释（恢复方法：删行首 `# `）：

- 裁掉：ADC、SPL06、DSHOT、GPS、BMI270、磁力计整组、PPS、PWM_OUT、RC 框架、RC 输入、TAP_ESC、蜂鸣器
- **MAVLINK + 数传裁不掉**：flight_mode_manager 编译期引用 `px4::params::MAV_SYS_ID`（参数在 mavlink 模块），已恢复并注明原因
- FLASH：1,496,956 B（81.6%）→ **1,350,108 B（73.6%）**
- 副作用：上电时 init/rcS 会为被裁驱动打印 `command not found`（无害，nsh 照常起）；想清静见理解11

---

## 驱动复现（重头戏）

板级理解清单过完后开始。驱动层与控制层跑完整复现循环。官方驱动在 `src/drivers/` 里当参考答案，自己的驱动新建 `my_` 目录（已建好第一个骨架）：

| 顺序 | 驱动 | 位置 | 参考 | 验证信号 |
|------|------|------|------|---------|
| 1 | my_bmi088（SPI IMU） | `src/drivers/imu/bosch/my_bmi088/` ✅骨架已建 | `bmi088/` | `listener sensor_accel` + 晃板子数值变 |
| 2 | my_spl06（I2C 气压计） | `src/drivers/barometer/goertek/my_spl06/` | `spl06/` | `listener sensor_baro` |
| 3 | my_qmc5883l（I2C 磁力计） | `src/drivers/magnetometer/my_qmc5883l/` | `qmc5883l/` | `listener sensor_mag` |
| 4 | 自由发挥：无参考新传感器 | 自选 | 只有数据手册 | 自己定义 |

启用方法：在 `default.px4board` 加对应 CONFIG 行，如：

```
CONFIG_DRIVERS_IMU_BOSCH_MY_BMI088=y
```

> 驱动复现会**消费板级定义**：总线表（`px4_spi_bus_initialize`）、timer 通道映射、init.c 的启动顺序。
> 报错弹回板级文件时，回来读对应的理解笔记。

---

## 常用命令

```bash
make micoair_h743-v2-kang_default           # 编译
make micoair_h743-v2-kang_default upload    # 烧写（实测不用按键：px_uploader 自动发 reboot -b；备胎=按住 BOOT+断电上电）
diff -ru boards/micoair/h743-v2 boards/micoair/h743-v2-kang   # 全量对比进度
```
