# ZHURONG 板卡校准

## 采样与配置约定

### 准备与两点计算

- **当前固件不会开启 MOS 输出**，只启动 HRTIM 计数器、ADC 和 CAN。
- 用独立仪表测得真实电压、电流，与稳定输入时的平均 ADC 码配对。
- 电压单位 V，电流单位 A；i_referee 裁判系统→A 为正，i_a / i_b A→B 为正。
- `default.toml` 给出理论值，公式为 **物理量=gain×单次平均 ADC 码+bias**。
- 两点选择应覆盖实际使用范围，避开 ADC 0/4095 饱和区；电流建议选零点和已知正/负电流点。
- 每点保持输入稳定，收集多次 ADC 平均码再取统计平均；不能把已滤波物理量反推成 ADC 码。
- CAN 校准：周期发送 0x061，bit2=1，读取 0x053 / 0x054，**sum 除以 8.0**，详见 [协议](protocol.md)。
- 也可用下面的 OpenOCD 方法读取全局监视结构体；两种方法使用相同通道顺序。
- 计算公式：`gain=(真实值2-真实值1)/(ADC2-ADC1)`，`bias=真实值1-gain*ADC1`。
- Python 工具只使用标准库，参数为两组 `--point 真实值 平均码`。
- 示例中的测量点仅演示工具用法，不能直接作为当前板实测值：

```powershell
python programs/ZHURONG/tools/calib.py v_a --point 10.0 1230.25 --point 25.0 3074.5
python programs/ZHURONG/tools/calib.py i_b --point 0.0 2047.5 --point 5.0 1799.0
```

### 写入每板覆盖项

- 先用 UID 计算 SN，或读取设备信息帧；当前板为 `ZR-095A70F7`。
- 每板 TOML 文件名必须与 `serial` 完全相同，使用大写十六进制和 8 位前导零。
- 当前板初始 revision=0，仅登记理论值。**每次改校准均将 revision 增加 1**。
- `note` 可记录仪表、日期和测量条件，不参与固件运行。
- 将工具输出追加到该板文件相应表中；若该表已存在，应修改现有 gain/bias，不能重复声明相同 TOML 表。
- 只写本板覆盖项，未写的 calibration / tuning 项自动继承 default。
- 一个通道可只覆盖 gain 或 bias，也可同时覆盖两者。
- 不要把其他板的测量结果写入 default；default 用于未登记板和共享理论值。
- 未登记板使用默认值，ERR 常亮、开机三响；CAN 0x052 flags bit0=0。
- 每板 revision 为 0..65535，达到上限前应调整版本管理策略。
- 生成器校验未知键、类型、SN 格式、文件名、重复 SN、零 gain 和实际使用项的范围。
- 构建会自动重新生成头文件，无需手动执行生成器。
- 构建并由操作者烧录后，复测两个校准点和中间点，确认符号、误差和重复性。
- 不通过修改 NTC 阈值来拟合温度：本程序只按原始平均码进行过温迟滞判断。

## OpenOCD 读取监视数据

### 地址与读取方法

- 结构体为 `volatile zhurong::g_monitor`，位于 SRAM，字段固定为 32 位 word，大小 **100 字节（25 words）**。
- 先从本次 ELF 查询地址，不要复用上次链接地址；`nm -C` 会显示反修饰符号名。
- 以下命令在仓库根目录执行，将 `<addr>` 替换为 nm 输出的十六进制地址（加 `0x`）：

```powershell
arm-none-eabi-nm -C -S temp/build-f334/programs/ZHURONG/ZHURONG.elf | Select-String 'zhurong::g_monitor'
openocd -f openocd/stm32f3/daplink.cfg -c "init; halt; mdw <addr> 25; resume; shutdown"
```

- `halt` 后读取可获得一致结构体，`resume` 恢复运行；该操作会暂时停止采样和 CAN 周期发送。
- OpenOCD `mdw` 显示十六进制 word；float 字段需要按 IEEE754 小端 binary32 解释，不是整数转换。
- 例如 Python `struct.unpack('<f', bytes.fromhex('0000803f'))[0]` 为 1.0；若 mdw 显示 `3f800000`，可用 `struct.unpack('<f', (0x3f800000).to_bytes(4,'little'))[0]`。
- 不停机在线读取时，36 kHz IRQ 可能在字段之间更新，不应用跨字段结果做精密计算。
- 首次启动后等待至少几个 DMA 周期再取样；sample_count 可用于确认采样 IRQ 已运行。
- **DMA 数组必须保留静态全局 SRAM `.bss` 存储**，主栈在 CCM，DMA 无法访问。
- 物理电压按原工程限幅到至少 0.4 V；低压校准必须读 adc_average，而非限幅后的电压。
- 电流物理量有一阶滤波，ADC 平均码没有该滤波；校准优先读取后者。

### 字段偏移

- 偏移相对于 `g_monitor` 起始地址，所有偏移单位为字节：
    - `0,4,8`：u32 UID W0/W1/W2。
    - `12`：u32 SN。
    - `16`：u32 registered，0 未登记 / 1 已登记。
    - `20`：u32 配置 revision。
    - `24,28,32,36,40,44`：float ADC 平均码，依次 I_A、I_REFEREE、V_A、I_B、V_B、NTC。
    - `48,52`：float v_a、v_b（V）。
    - `56,60,64`：float i_referee、i_a、i_b（A）。
    - `68`：float ntc_raw，等于 NTC 平均码，不是摄氏度。
    - `72`：float i_chassis（A），`i_referee-i_a`。
    - `76`：float p_referee（W），`v_a*i_referee`。
    - `80,84`：float p_a、p_b（W），两侧功率绝对值。
    - `88`：float efficiency，无单位，沿用原工程低功率回退 0.4。
    - `92`：float cap_charge，累计 i_b 样本和；除以名义 36000 得 C，不是额定电容值。
    - `96`：u32 sample_count，每次 MREP IRQ 加一，自然回绕。
- UID/SN/revision 开机写一次，其余字段由 MREP 更新；CAN 任务会短暂关中断复制一致快照。
