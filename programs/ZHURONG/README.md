# ZHURONG 超电采样固件

## 功能与目录

- 面向 F334_SCPW_general / STM32F334R8T6，提供 ADC 采样、每板校准、UID 序列号和 CAN 遥测。
- **HRTIM 仅启动计数器以触发 ADC，TA1/TA2/TB1/TB2 始终关闭**；enable_dcdc 仅记录并用于状态灯。
- 不包含功率环、MOS 控制、IWDG、TIM16 负载测量或 Option Byte 板号。
- `include/`、`src/`：模拟前端、配置选择、序列号、CAN、RTOS 钩子。
- `device_cfg/`：完整理论默认配置与每板覆盖项，构建时生成只读 constexpr 表。
- `tools/`：Python 3.11 标准库工具，无第三方依赖。
- `docs/`：[CAN 协议与序列号](docs/protocol.md)、[校准步骤](docs/calibration.md)。
- 当前板 `ZR-095A70F7` 已登记，但 **revision=0，仅有理论值，尚未实测校准**；“已登记”不等于完成精度验证。

## 构建与烧录

在仓库根目录执行，需 CMake、Ninja、arm-none-eabi 工具链、Python ≥3.11：

```powershell
cmake -S . -B temp/build-f334 -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build temp/build-f334 --target ZHURONG.elf
```

- 产物位于 `temp/build-f334/programs/ZHURONG/`，包括 ELF、BIN、HEX 和 MAP。
- 修改任意 TOML 后再次构建会自动重新生成 `generated/device_cfg_table.h`。
- 新增每板文件也会触发 CMake 重新扫描，不要直接编辑生成头。
- 下列为手动烧录命令，**本次交付不执行烧录**：

```powershell
openocd -f openocd/stm32f3/daplink.cfg -c "program temp/build-f334/programs/ZHURONG/ZHURONG.elf verify reset exit"
```

- 已登记板开机短响一次，未登记板三次；未登记板 ERR 灯常亮。
- 已登记板过温时 ERR 灯以 200 ms 周期闪烁，无错误时熄灭；STAT 灯按 enable_dcdc 请求常亮或熄灭（无输出）。
- ADC DMA 缓冲位于 SRAM `.bss`，不能移到 CCMRAM 主栈。
