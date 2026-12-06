# CH592-LINK

基于 WCH CH592F（RISC-V 60MHz，26KiB RAM）实现的 **USB / BLE 双模 SWD 调试烧录器**。

- **USB 有线调试烧录**：标准 CMSIS-DAP v2（WinUSB Bulk），Windows 免驱即插即用，兼容 OpenOCD 与 Keil MDK。
- **BLE 极速无线烧录（v0.6.3）**：配合本地网页（Web Bluetooth）直接写入 `.hex` / `.bin`。自动协商 `CI 7.5ms + ATT MTU 512 + 2M PHY + DLE 251B`，启用目标端最高 `12KiB` SRAM 缓冲与块级内联硬件 Flash CRC32 校验，STM32F407 无线写入达 **`24.65 KiB/s`**（40KiB 全流程 **`2.97s`**，140KiB 全流程 **`8.98s`**），STM32F103 40KiB 全流程 **`5.47s`**（均已快于有线 Keil 命令行）。
- **硬件 SPI0 原生 2 线 SWD**：仅需 `PA13(SWCLK) / PA15(SWDIO) / GND` 三根线直连，无需外接限流电阻，最高支持 10MHz；`src/link_config.h` 保留 `CONFIG_SWD_HW_SPI` 编译开关以随时回退软 GPIO 模式。

当前已完成 **STM32F103C8T6**、**STM32F407VET6（512KiB）** 与 **STM32F407VGT6（1MiB）** 的 OpenOCD、Keil 与 BLE 全流程实板验证；另内置 STM32F3 单 Bank 支持（待实板验证），GD32F303VET6 已验证 SWD 识别。

## 接线与供电

### 默认接线（硬件 SPI0 2 线模式）

默认配置：`CONFIG_SWD_HW_SPI = 1`、`CONFIG_SWD_HW_SPI_2WIRE = 1`：

| CH592 引脚 | 目标 STM32 引脚 | 说明 |
| :--- | :--- | :--- |
| `PA13`（SCK0） | `SWCLK` | 硬件 SPI0 时钟输出 |
| `PA15`（MISO / SDX） | `SWDIO` | 硬件 SPI0 2 线半双工数据，无需外接电阻 |
| `GND` | `GND` | 共地连接 |

可选编译模式（修改 `src/link_config.h` 后重新编译）：
- **3 线硬件 SPI0 模式**：设 `CONFIG_SWD_HW_SPI_2WIRE = 0`，将 `PA14` 串联 `330Ω ~ 470Ω` 限流电阻后与 `PA15` 并接至目标 `SWDIO`。
- **软 GPIO 兼容模式**：设 `CONFIG_SWD_HW_SPI = 0`，引脚恢复为 `PA5 → SWCLK`、`PA4 → SWDIO`。

布线与供电注意事项（基于 CH592 官方评估板 EVT 实测）：
- 建议使用 **10cm 以内短杜邦线**（本次 10MHz F4 / 5MHz F1 实测均使用 10cm 杜邦线直连，零错包），避免 `SWCLK` 与 `SWDIO` 长距离缠绕并行。
- 请勿使用 CH592 的 `3.3V` 引脚反向为 STM32F4 等高功耗目标板供电。有线调试建议两板独立 USB 供电；纯无线 BLE 场景可由目标板 `3.3V` 为 CH592 供电，或为 CH592 独立供电。
- 在纯无线供电或较长杜邦线环境下若遇到高频干扰，可在网页端「调试与回退选项」中将 SWCLK 降为 `2 MHz` 或 `5 MHz`。

## 快速上手

1. **烧录探针固件**：使用 WCHISP 工具将 `firmware/CH592-LINK-0.6.3.hex` 下载至 CH592。
2. **OpenOCD（USB）**：插入 USB 后免驱自动识别：
   ```bash
   # STM32F4（最高 10MHz）
   openocd -f interface/cmsis-dap.cfg -c "transport select swd" -f target/stm32f4x.cfg \
     -c "adapter speed 10000; program firmware.hex verify reset exit"

   # STM32F1（复位默认 8MHz HSI，建议 4~5MHz）
   openocd -f interface/cmsis-dap.cfg -c "transport select swd" -f target/stm32f1x.cfg \
     -c "adapter speed 5000; program firmware.hex verify reset exit"
   ```
3. **Keil MDK（USB）**：先断开网页蓝牙连接或点击「释放会话」（USB 与 BLE 会话互斥），在工程 `Debug` 设置中选择 `CMSIS-DAP Debugger` 并将端口设为 `SW`。
4. **BLE 无线烧录**：双击 `web/start.cmd`，在 Windows Chrome 或 Edge 中打开本地 `http://localhost:...` 页面，连接 `CH592-LINK` 识别目标后选择 `.hex` / `.bin` 即可烧录：
   - **极速流式默认启用**：连接 `v0.6.x` 固件时自动协商 `CI 7.5ms + ATT MTU 512 + 2M PHY + DLE 251B`，按目标 SRAM 容量自动启用最高 `12KiB` 块缓冲，单帧 `488B` 有效负载（精确对齐 `2 × 251B` DLE 空口包）无应答直发，目标端每写完一块立即执行硬件 Flash 回读 CRC32 校验。
   - **写前拦截与防烧错**：擦写前自动校验向量表、F1/F4 目标匹配与 `DBGMCU_ID`；流式阶段任何丢帧、偏移错位或 CRC 异常均在触碰 Flash 前拒绝，不断连自动单块重传。
   - **兼容与调试回退**：连接 `v0.5.0` 等旧固件时自动回退兼容协议；网页端「调试与回退选项」支持手动切换旧协议模式（`139B` / `20B`）、流式块大小、SWCLK 速率、帧间隔、实时 BLE 连接间隔（CI）、额外 1KiB 页 CRC32 复核、完整逐字节读回及链路参数诊断。

## 实测数据（v0.6.3）

以下数据均在 **硬件 SPI0 2 线模式 + 10cm 杜邦线直连（无外接电阻、零错包）** 条件下实板测得。

### BLE 无线烧录（极速流式 12KiB + 内联硬件 Flash CRC32）

链路协商结果：`CI 7.50ms · MTU 512 (RX 509B / Notify 255B) · PHY TX 2M / RX 2M · DLE TX 251B / RX 251B`，全程 **0 重传 / 0 丢包**。

| 目标芯片 | 测试镜像 | 擦除 | 写入 + 内联校验 | 写入有效速度 | 全流程总耗时 | 对比 v0.5.0 |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| STM32F407VET6 | `40.18 KiB` | 1.29s（3 扇区 48KiB） | **1.67s** | **24.00 KiB/s** | **2.97s**（13.53 KiB/s） | 总耗时 **42.97s → 2.97s**（提速 **14.5×**） |
| STM32F407VET6 | `140.14 KiB` | 3.29s（6 扇区 256KiB） | **5.69s** | **24.65 KiB/s** | **8.98s**（15.61 KiB/s） | 写入提速 **~24×**（原 ~1.04 KiB/s） |
| STM32F103C8T6 | `32.13 KiB` | 2.02s（33 页） | **1.92s** | **16.71 KiB/s** | **3.94s**（8.16 KiB/s） | 空口仅 `0.67s`，接近 F1 Flash 写入上限 |
| STM32F103C8T6 | `40.17 KiB` | 2.67s（41 页） | **2.80s** | **14.35 KiB/s** | **5.47s**（7.35 KiB/s） | 总耗时 **46.02s → 5.47s**（提速 **8.4×**） |

> 注：CH592 片上分段耗时实测：F407 `140.14 KiB` 为空口收帧 `4.34s`（~32.3 KiB/s）、SPI0 写目标 SRAM `0.77s`（~181 KiB/s）、STM32 Flash 烧录 + 硬件 CRC32 `1.07s`；F103 `32.13 KiB` 为空口收帧 `0.67s`（~47.9 KiB/s）、SPI0 写目标 SRAM `0.17s`（~193 KiB/s）、STM32 Flash 烧录 + 硬件 CRC32 `1.15s`。

### OpenOCD（USB CMSIS-DAP v2）

| 目标芯片 | 时钟 | 测试项 | 耗时 | 有效速度 |
| :--- | :---: | :--- | :---: | :---: |
| STM32F407VET6 | 10MHz | 128 KiB 连续读（`dump_image`） | 1.02s | **125.39 KiB/s** |
| STM32F407VET6 | 10MHz | 140.14 KiB 纯写入（预擦除） | 1.44s | **97.15 KiB/s** |
| STM32F407VET6 | 10MHz | 140.14 KiB 校验（`verify_image`） | 1.28s | **109.07 KiB/s** |
| STM32F407VET6 | 10MHz | 40.18 KiB 全流程（擦+写+校+复位，三轮中位数） | **2.17s** | **18.55 KiB/s** |
| STM32F103C8T6 | 5MHz | 64 KiB 连续读（`dump_image`） | 0.58s | **111.24 KiB/s** |
| STM32F103C8T6 | 5MHz | 40.17 KiB 全流程（擦+写+校+复位，三轮中位数） | **3.47s** | **11.57 KiB/s** |

### Keil MDK（`UV4 -f` 命令行三轮中位数）

| 目标芯片 | 镜像大小 | 耗时 | 有效速度 |
| :--- | :---: | :---: | :---: |
| STM32F407VET6 | 40.18 KiB | **4.18s** | **9.61 KiB/s** |
| STM32F103C8T6 | 40.17 KiB | **5.80s** | **6.93 KiB/s** |

注：
1. Keil 项为命令行 `UV4 -f` 自动化实测，包含进程启停开销；在 Keil 界面内直接执行 Download 耗时更短。
2. STM32F103 写入速率受限于目标 Flash 半字编程硬件耗时。

## 目录结构

| 目录 | 说明 |
| :--- | :--- |
| `firmware/` | 预编译 CH592 固件（`CH592-LINK-0.6.3.hex`） |
| `src/` | CH592 固件源码（硬件 SPI0 / 软 GPIO SWD 驱动、CMSIS-DAP v2、BLE 极速流式烧录引擎、目标芯片表） |
| `target_loader/` | 运行于目标 STM32 SRAM 内的 Thumb 擦写与内联硬件 CRC32 校验程序（F1/F3 与 F4） |
| `web/` | Web Bluetooth 烧录网页端（`WEB 0.6.3`）及本地启动脚本（`start.cmd` / `serve.py`） |
| `tools/` | 固件构建脚本 `build_ble.py` 与目标端 loader 构建脚本 `build_target_loaders.py` |
| `test_firmware/` | STM32F103 / STM32F407 预编译测试固件（`.bin` / `.hex`） |
| `Ld/` | CH592 链接脚本（Flash 与 `.highcode` RAM 分区定义） |
| `ble_sdk/` | WCH CH59x 官方 BLE 协议栈、外设驱动与启动文件 |
| `third_party/` | CherryUSB 1.5.3 USBFS 协议栈及 CH58x/CH59x 端口适配 |

## 从源码构建

在 Windows 上安装 Python 3，准备 WCH RISC-V GCC（已验证 8.2.0）以及 Cortex-M Thumb 工具链（支持 `arm-none-eabi-gcc` 或 Clang + LLD）。将环境变量 `CH592_RISCV_BIN` 与 `CH592_THUMB_TOOLS` 分别指向对应工具的 `bin` 目录；若工具位于 `PATH` 中，或 `arm-none-eabi-gcc` 与 RISC-V GCC 位于同级工具链目录，可省略 `CH592_THUMB_TOOLS`。

在仓库根目录执行：

```bash
python tools/build_ble.py
```

构建脚本会自动编译 Cortex-M Thumb loader 与 CH592 固件，输出 `.hex`、`.elf`、`.map` 与 `build_report.json` 至 `obj/ble_build/`，并强制校验保留栈空间不少于 4KiB（当前 `v0.6.3` 编译 **0 警告**，保留栈空间 **`4,260 B`**）。

## 变更记录（v0.5.0 → v0.6.3）

- **BLE 极速流式烧录引擎**：将 CH592 BLE 链路升级至 `ATT MTU 512`（`BLE_BUFF_MAX_LEN=516`），连接后自动协商 `CI 7.5ms`、`2M PHY` 与 `DLE 251B`（显式调用 `LL_SetDataLength`），修复 `gapPhyUpdateEvent_t` 状态字节判定；新增无应答流式帧与块级提交协议（`488B` 负载对齐 `2 × 251B` DLE 空口包），丢帧或 CRC 校验异常均在写入 Flash 前拦截并单块重传。
- **目标端 12KiB Loader 与内联硬件 CRC32**：重构目标 SRAM 布局（最高 `12KiB` 数据缓冲，按目标 SRAM 容量自动封顶）；F4 Loader 启用 32 位字编程（`PSIZE_X32`）；F1/F3 与 F4 Loader 均在烧录后直接执行 16 项半字节查表 CRC32 硬件回读校验；CH592 侧将 BLE SRAM 写入切换至 `.highcode` 硬件 SPI0 突发通道（140KiB 写目标 SRAM `2.86s → 0.77s`）。
- **网页端升级至 `WEB 0.6.3`**：自动识别固件能力并启用极速流式模式，兼容 `v0.5.0` 旧固件自动回退；新增「调试与回退选项」折叠面板（旧协议回退、流式块大小、SWCLK 速率、帧间隔、CI 实时切换、额外 1KiB 页 CRC32、完整读回及链路参数诊断）。
- **代码架构清理与重构**：移除 6 个废弃历史源码文件，拆分 `target_arm_swd` 为核心与 BLE 模块，统一 `link_config.h` 与编解码内联头 `link_codec.h`，硬件 SPI 与软 GPIO 回退模式均实现 0 编译警告。

第三方组件及来源见 [THIRD_PARTY.md](THIRD_PARTY.md)。
