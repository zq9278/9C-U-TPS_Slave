# 9C-U-TPS 硬件 PCBA 原理图重绘与双门禁审计报告（`Seahan1/kicad-agent` + `pcb-design-skill`）

- **项目名称**：`9C-U-TPS` 台式热脉动睑板腺治疗仪（湖南久辰智能医疗设备有限公司）
- **EDA 工具**：KiCad `10.0.9`（`kicad-cli` / `pcbnew`）
- **双规范基线**：
  - 原理图规范：[`Seahan1/kicad-agent`](https://github.com/Seahan1/kicad-agent)（`.agents/skills/kicad-schematic-design/SKILL.md`）
  - PCB 与工程质量门禁：[`xutianq999/pcb-design-skill`](https://github.com/xutianq999/pcb-design-skill)（`project_report.py` + `run_drc.py`）
- **更新日期**：2026-12-21
- **工程根目录**：`02_Hardware/01_EDA_Projects/`
- **当前审核状态**：**`needs_review`**（全部 **6/6** 块板通过 `Seahan1/kicad-agent` 严格 ERC 零违规门禁、`kicad_agent_analyzer.py` 独立结构分析及 `pcb-design-skill` 双门禁；**0 ERC Errors / 0 ERC Warnings / 0 Floating `PWR_FLAG` / 0 Missing MPN / 0 DRC Errors / 0 Unconnected Items / 0 Schematic Parity 冲突**）

> [!CAUTION]
> **医疗器械安全与合规声明（改版 / 打样 / 临床发板前必读）**
> 本目录中 6 个 KiCad 10.0 工程依据制版 Gerber / Excellon 钻孔 / BOM / 坐标（CPL）/ IPC-D-356A 网表 / 飞针测试网表与固件 `.ioc` 反推并按 `Seahan1/kicad-agent` + `pcb-design-skill` 规范重建，**并非原始 Altium / 立创源文件**。
> 依照两项规范要求：**0 ERC / 0 Analyzer / 0 DRC 错误仅表示达到可评审的工程基线（`needs_review`），绝不等同于数据手册合规性、控制环路稳定性、热裕量、IEC 60601-1 医疗安规或量产签发（manufacturing sign-off）**。打样或量产前必须由硬件工程师逐项完成第 1 节风险清单的人工复核与样机实测。

---

## 1. 按风险优先级排列的人工复核清单（Highest-Risk Medical & Electrical Items First）

1. **【P0 最高风险 / IEC 60601-1 2×MOPP 医疗安规】04 急停继电器板 (`101004000317`)**
   - 核验 220V AC 市电 `AC_L_IN` / `AC_N_IN` 之间、继电器 `K1`/`K2` (`JQX-13FA`) 220VAC 线圈侧与开关触点侧之间的电气间隙与爬电距离是否满足 IEC 60601-1 2×MOPP 要求。
   - 核验 3 条 `1.5 mm` 闭合高压隔离铣槽加工公差与阻焊开窗挂锡厚度；确认外接双常闭（Dual-NC）急停开关 `P2` 断线/粘连单一故障态均能可靠切断双极市电。
2. **【P0 最高风险 / 患者眼表热安全】02 热脉动控制主板 (`101004000311`)**
   - 本板无原始 IPC 网表，电气连接由 50 µm 4 层光栅反推并交叉校验固件 `.ioc`，现已完成 **7 页 100% 纯手连真实电路拓扑重绘（0 散件网格、159/159 网络引脚级 100.00% 数学等价验证）**。发板前必须逐点核对：
     - **硬件独立自锁过温保护（Latching OTP）**：`U8`/`U9` (`TLV9051IDBVR`) NTC 缓冲 → `U6`/`U7` (`LM2903DGKR`) 双比较器（Comp2 过温翻转基准 `V_ref = 3.3V × 4.7k / (10k + 4.7k) = 1.055 V`，Comp1 自锁基准 `1.65 V`，双路集电极开路线与输出 `OTP1/2_GATE` 直接切断低边开关 `Q1`/`Q2 AO3400A`，需 MCU 脉冲 `OTP1/2_RESET` 复位）及耗材识别/一次性熔丝回路 `Q7–Q14`，确保在 MCU 死机或单一故障下仍满足患者接触温度上限（`≤ 44.5 °C`）。
     - **双路恒流加热驱动与 RTD 精密测温**：核验 `U4`/`U5` (`TPS92200D2DDCR`) 检流电阻 `R26`/`R27` (`68 mΩ`，理论满载恒流 `I_out = 0.099 V / 0.068 Ω ≈ 1.46 A`) 额定功率与热耗散；已按 TI `ADS1248IPWR` (TSSOP-28) 官方引脚完全修正 `U3` 符号定义（`Pin 9 = VREFOUT` 接 `C19 22 µF`、`Pin 10 = VREFCOM`、`Pin 17/18 = AIN6/AIN7`、`Pin 19/20 = IEXC1/IEXC2` 经 `0 Ω R16/R17` 激励双路 RTD）并完整绘出 4 路 `4.99 kΩ / 4.7 nF CM / 47 nF DM` 差分抗混叠 RC 滤波梯形网络。
     - **DNP 空贴与机壳地**：核实 `C1`、`R1`、`R46`、`R47` 空贴状态及 `H4 (CHASSIS_GND)` 的 EMC/安规接法。
3. **【P1 高风险 / 电源电流余量】06 状态装饰灯板 (`101004000399`)**
   - 51 颗 `XL-1010RGBC-WS2812B` 全白满亮峰值电流可达 `1.5–2.5 A`（典型动画约 `0.76 A`），而板载入口 `CN1` (`WAFER-GH1.25-3PLB`) 典型单针额定电流为 `1.0 A`。**必须在固件中对 LED 亮度/占空比设硬件安全上限，或评估升级供电端子线径**。
   - 贴片前核对 51 颗 1010 封装灯珠 1 脚丝印缺口方向与旋转角。
4. **【P1 高风险 / 高速 SI、医疗隔离与制板工艺】01 RK3576 核心板底板 (`101004000309`)**
   - 现已完成 **7 页 100% 纯手连真实电路拓扑重绘（0 散件网格、406/406 器件、304/304 IPC-D-356A 网表引脚级 100.00% 数学同构验证）**，原生升级至 KiCad 10 (`version 20260306`) 并补全完整 `(instances ...)`，GUI 打开 **0 自动修复弹窗**。发板前仍须逐项核验：
   - 核验 4 层叠层 `JLC04161H-7628` 下 USB2/USB3 (`90 Ω`)、eDP/RGMII (`100 Ω`) 差分阻抗控制要求。
   - 核验以太网隔离变压器 `L4` (`350 uH`) 及 `J_ETH1` (`RJ45`) 对外部医院网络的隔离耐压（IEC 60601-1 `1.5 kVrms` SIP/SOP 要求），以及 `EARTH2`（USB 屏蔽壳）与 `EARTH3`（RJ45 屏蔽壳）经 `1 nF/1206 || 1.2 MΩ/1206` RC 桥接至逻辑 `GND` 的 Y 电容耐压与安规爬电距离。
   - 原板 `EARTH2` 边沿屏蔽环距板边 `0.091 mm`（已按 `0.085 mm` 还原匹配），建议后续改版内缩至 `≥ 0.25 mm`；确认 86 处紧凑过孔 `hole_to_hole`（最小 `0.226 mm`）符合目标板厂工艺。
   - 同步 10 个规范化重映射位号至新版生产 BOM/CPL（`1000M→J_ETH1`, `power_on/reset/load→SW_PWR1/SW_RST1/SW_LOAD1`, `L_AUDIO/R_AUDIO→J_LAUDIO1/J_RAUDIO1`, `1.8V/3.3v/5v/USB_5v→TP_*`）；确认 `D150` (`PESD7V0L1BSLAZ`) 1 脚在原 IPC 网表中为 `NC`（原理图已显式标 `X`，改版可评估补接 `GND`）。
5. **【P2 中风险 / BOM 矛盾与上电时序】03 开关板 (`101004000313`) & 05 电源管理板 (`101004000333`)**
   - 03 号板原 BOM 中 `R1–R4` 的 `Comment` 为 `47K` 而 `Value` 为 `15K`（当前按 `15K` 建库，单路电流 `0.60 mA`），采购/改版前须以实板金样实测确认。
   - 05 号板核实 `U1 TPS54202` 启动门限 `EN` 分压（`R2=510k` / `R5=100k`）及 `CH1–CH3` 三路 12V 高边开关（`DTC143ZE → 120P03 PMOS`）感性负载浪涌电流。

---

## 2. 独立自动化证据汇总（ERC / 结构分析器 / PCB 双门禁分列报告）

严格遵循 `Seahan1/kicad-agent` 证据分离原则，以下将 **KiCad 10.0.9 官方 ERC**、**独立 S-expr 结构分析器（`kicad_agent_analyzer.py`）** 与 **`pcb-design-skill` 双门禁（`project_report.py` + `run_drc.py`）** 分列报告：

| 序号 | 工程名 / 物料号 | 页数 & 图幅 | 器件 / 网络 / 导线数 | **KiCad ERC (`--severity-all`)** | **Analyzer 结构检查 (`kicad_agent_analyzer.py`)** | **PCB DRC & 一致性 (`--refill-zones --schematic-parity`)** | **`pcb-design-skill` 门禁** |
| :---: | :--- | :--- | :---: | :---: | :--- | :--- | :---: |
| **01** | `RK3576_BaseBoard_V03`<br>`101004000309` (4L) | **7 页**<br>(A3 + A0 + 5×A1) | 406 / 509 / 1,683<br>(100% 手连 / 0 散件网格) | **rc=0**<br>0 err / **0 warn** | **PASS**: Dup=0, MissingFP=0,<br>**MissingMPN=0**, **FloatPwrFlag=0** | **0 err** (234 warn)<br>Unconn=**0**, Parity=**0** | **`needs_review`**<br>`blockers=[]`, `run_drc=0` |
| **02** | `ThermalPulsation_Main_V03`<br>`101004000311` (4L) | **7 页**<br>(A4 + 4×A2 + 2×A3) | 274 / 188 / 915<br>(100% 手连 / 0 散件网格) | **rc=0**<br>0 err / **0 warn** | **PASS**: Dup=0, MissingFP=0,<br>**MissingMPN=0**, **FloatPwrFlag=0** | **0 err** (8 warn)<br>Unconn=**0**, Parity=**0** | **`needs_review`**<br>`blockers=[]`, `run_drc=0` |
| **03** | `Switch_Board_V01`<br>`101004000313` (2L) | 1 页 (A4) | 10 / 12 / 22 | **rc=0**<br>0 err / **0 warn** | **PASS**: Dup=0, MissingFP=0,<br>**MissingMPN=0**, **FloatPwrFlag=0** | **0 err** (**0 warn**)<br>Unconn=**0**, Parity=**0** | **`needs_review`**<br>`blockers=[]`, `run_drc=0` |
| **04** | `StopRelay_Board_V01`<br>`101004000317` (2L) | 1 页 (A4) | 6 / 10 / 43 | **rc=0**<br>0 err / **0 warn** | **PASS**: Dup=0, MissingFP=0,<br>**MissingMPN=0**, **FloatPwrFlag=0** | **0 err** (13 warn)<br>Unconn=**0**, Parity=**0** | **`needs_review`**<br>`blockers=[]`, `run_drc=0` |
| **05** | `PowerManage_Board_V01`<br>`101004000333` (2L) | 1 页 (A3) | 66 / 55 / 198 | **rc=0**<br>0 err / **0 warn** | **PASS**: Dup=0, MissingFP=0,<br>**MissingMPN=0**, **FloatPwrFlag=0** | **0 err** (52 warn)<br>Unconn=**0**, Parity=**0** | **`needs_review`**<br>`blockers=[]`, `run_drc=0` |
| **06** | `StatusLight_Board_V01`<br>`101004000399` (2L) | 1 页 (A3) | 106 / 57 / 421 | **rc=0**<br>0 err / **0 warn** | **PASS**: Dup=0, MissingFP=0,<br>**MissingMPN=0**, **FloatPwrFlag=0** | **0 err** (199 warn)<br>Unconn=**0**, Parity=**0** | **`needs_review`**<br>`blockers=[]`, `run_drc=0` |
| **合计** | **6 个独立 KiCad 10.0.9 工程** | **18 页原理图** | **868 / 831 / 3,282** | **6/6 rc=0**<br>**0 err / 0 warn** | **6/6 PASS (`KA_ANALYZER_RC=0`)** | **6/6 0 err / 0 unconn / 0 parity** | **6/6 `needs_review`** |

> [!NOTE]
> **较上一轮重构的核心提升（`Seahan1/kicad-agent` 专项重绘成果）**
> 1. **严格零 ERC 警告（8 → 0）**：修复 `kicad_re_lib.py` 继承符号抽取逻辑（完整保留 `(extends "...")` 父符号的 `pin_names`、`exclude_from_sim`、`in_bom`、`on_board`、`in_pos_files`、`duplicate_pin_numbers_are_jumpers` 头部属性），彻底清零全部 8 处 `AO3400A` `lib_symbol_mismatch` 告警。
> 2. **零悬空 `PWR_FLAG`**：将全部 6 块板的 `PWR_FLAG` 直接挂接在物理电源入口端子/电感/母线有效导线上（如 05 号板 `P1`/`L1`、06 号板 `CN1`、02 号板 `+12V`/`+5V`/`GND`、01 号板 `GND`），彻底消除孤立角落悬空 `PWR_FLAG`。
> 3. **引脚直挂拓扑与功能分区框**：
>    - 全部 15 张原理图统一采用蓝色虚线功能框（`add_block_frame`）+ 蓝色工程设计/计算/安规备注（`add_note_box`）。
>    - 04 号板重构为 **100% 正交直连母线**（4 列垂直母线贯通 `P1`/`P2 → K1`/`K2 → P3`/`P4`，消除全部纯标签跳转）。
>    - **02 号热脉动控制主板（7 页 100% 纯手连重绘）**：彻底消除底部被动器件散件网格（`0` 散件阵列），全部 274 颗器件按真实电路拓扑分布于 6 张功能子页（`01_Power_Tree`、`02_MCU_STM32G070`、`03_RTD_Pressure_RS232`、`04_Heater_Ch1`、`05_Heater_Ch2`、`06_Valves_Pumps`）+ A4 总页，完整还原 Buck 反馈/自举回路、STM32 晶振/SWD/OLED/EEPROM/UI 直连、ADS1248 4 路差分 RC 滤波梯形网络、双路对称 TPS92200 + TLV9051 + LM2903 自锁 OTP 保护及 P4/P5 引脚直挂 ESD、JSM27524→AO3400A→DSS24→扼流圈直驱链路；原生升级至 KiCad 10 格式（`version 20260306`）并补全全部 `(instances ...)`，GUI 打开 **0 自动修复提示**，且深/浅色主题渲染均高对比度清晰可读。
>    - **01 号 RK3576 核心板底板（7 页 100% 纯手连深度重绘）**：彻底清除原“Remaining Support Passives”散件数组与匿名 `NetCxx/NetRxx/NetDxx` 标签跳转，全部 406 颗器件按真实电路连通性重划为 **1 张 A3 总页 + 6 张功能子页**（`01_Core_B2B_eDP_WiFi`、`02_Power_Tree`、`03_Ethernet_PHY`、`04_USB_Hub_Ports`、`05_Audio_Codec_Amp`、`06_RS232_RTC_WDT_IO`）；所有多脚 IC（`U1/U2/U5/U6`、`U3`、`L4`、`U8/U9/U26/U25`、`U20/U19`、`U21/U24`、`U100`、`U29/U30`、`U18`）统一按官方数据手册真实引脚名与功能分区重构，完整实现从左到右直连拓扑（12V 入口+4 路同步 Buck、RGMII→RTL8211F→TVS→L4 磁珠→RJ45+LED 驱动、VBUS 开关+CH334F+CMC+USB3 流经式 ESD `D7/D8`+Type-C、ES8388→AC 耦合→PAM8006 Class-D→左右扬声器、双 SP3232 四路 RS232+PCF85063 RTC+74LVC1G125/TPV6823V 看门狗与按键、eDP 10 颗耦合电容+WiFi RF Pi 匹配）；原生升级至 KiCad 10（`version 20260306`）+ 完整 `(instances ...)` + 深/浅双主题高对比度蓝框与水平可读标注，经 **304/304 IPC-D-356A 严格 1:1 网表同构校验**、0 ERC / 0 DRC 及深浅双版 7 页 PDF 逐页目检通过。
> 4. **全量 BOM `MPN` / `Description` 字段同步**：868 个器件全部写入原理图 `MPN` 与 `Description` 字段并自动镜像至 PCB 封装属性，保持 `0 schematic_parity:footprint_symbol_field_mismatch`。

---

## 3. 跨板外部接口台账（External Interface / Endpoint Ledger）

| 源板卡 & 连接器 | 关键引脚信号 | 目标板卡 / 外部设备 | 关键电气与极性核对项 |
| :--- | :--- | :--- | :--- |
| **04 急停板 `P1`** (`B2P3-VH`) | `1=AC_L_IN`, `2=AC_N_IN` (跳中针) | 220V AC 市电输入插座 | 2×MOPP 间隙/爬电核对 |
| **04 急停板 `P2`** (`ZX-5557-2x2`) | `1=ESTOP_L_COIL`, `2=ESTOP_N_COIL`, `3=AC_N_IN`, `4=AC_L_IN` | 面板双常闭（Dual-NC）急停按键 | 按下同时切断 `K1`/`K2` 220VAC 线圈 |
| **04 急停板 `P3`/`P4`** (`B3P-VH`) | `P3=AC_L_OUT`(3 脚并联), `P4=AC_N_OUT`(3 脚并联) | 医用 12V 开关电源输入 | 双极同步断开 |
| **05 电源管理板 `P1`** (`ZX-VH3.96-4P`) | `1/2=+12V`, `3/4=GND` | 12V 医用开关电源输出 | `F1` (`30V/200mA` PTC) 仅保护控制 Buck 支路 |
| **05 电源管理板 `P2`** (`HC-5566-2x3A`) | `1/3/5` = `+12V_CH3`/`+12V_CH2`/`+12V_CH1`, `2/4/6` = `GND` | 01 核心底板 `DC_IN_12V`、02 主控板 `P25` 及负载 | 确认 3 路高边 PMOS 通道与整机线束一一对应 |
| **05 电源管理板 `P4`** (`ZX-HY2.0-4P`) | `1=+12V`, `2=KEY_LED_K`, `3=KEY_SW_DET`, `4=GND` | **03 开关板 `P1`** (`LED_PWR`, `LED_GND`, `SW_OUT`, `SW_COM`) | 已核对极性 100% 匹配（Q7 低边拉低点亮背光） |
| **05 电源管理板 `P3`** (`ZX-HY2.0-4P`) | `RS232_TX_EXT`, `RS232_RX_EXT`, `GND` | **01 核心底板** RS232 接口 (`CN2`/`CN5`/`CN6`/`CN7`) | 双路 `60V/50mA` PTC + `SMAJ15CA` TVS 保护 |
| **02 热脉动主板 `P4`/`P5`** (`PHB2.0-2x5`) | `HEAT1/2_OUT`, `HEAT1/2_RET`, `RTD1/2_P/N`, `NTC_IN`, `FUSE_DRV/SENSE` | 左/右眼热脉动治疗头一次性耗材 | 患者应用部分（Applied Part）热安全与电气隔离重点 |
| **02 热脉动主板 `P6`/`P9`/`P12`** | `VALVE1/2_P/N`, `PUMP1/2_P/N` | 2× 电磁阀 + 2× 气泵 | `Q3–Q6 AO3400A` + `D3–D5/D9 DSS24` 续流 + `L5–L8` 3A 扼流圈 |
| **01 核心底板 `CN11`** (`GH1.25-3P`) | `1=VCC_5V`, `2=SPI0_MOSI_M0`, `3=GND` | **06 状态灯板 `CN1`** (`3=+5V`, `2=DATA_IN`, `1=GND`) | **注意线序反插检查**：`CN11` 1 脚为 5V、`CN1` 3 脚为 5V（与反向线束匹配，实机须核对） |

---

## 4. 关键电路计算与裕量核对（Electrical & Thermal Margin Notes）

- **01 RK3576 核心板底板四路同步 Buck 电源树（`02_Power_Tree.kicad_sch`）**：
  - `U1` (`TMI3255S`, 12V → `VCC_5V`)：$$V_{\text{out}} = 0.6\text{ V} \times \left(1 + \frac{220\text{ k}\Omega}{30\text{ k}\Omega}\right) = 5.00\text{ V}$$（`R4=300k / R5=51k / C13=100nF` 软启动使能，`V_EN = 1.74 V @ 12V`）。
  - `U2` (`SY8113BADC`, 12V → `VCC_3V3`)：$$V_{\text{out}} = 0.6\text{ V} \times \left(1 + \frac{137\text{ k}\Omega}{30\text{ k}\Omega}\right) = 3.34\text{ V}$$（由 `VCC_5V` 经 `R7/R8 = 10k/10k` 时序使能）。
  - `U5` (`SY8113BADC`, 12V → `VCC_USB_5V`)：$$V_{\text{out}} = 0.6\text{ V} \times \left(1 + \frac{75\text{ k}\Omega}{10\text{ k}\Omega}\right) = 5.10\text{ V}$$（补偿后级 `U8/U9 SY6280` 与 `U26 CH217K` 限流开关压降）。
  - `U6` (`SY8089A1AAC`, 5V → `VCC_1V8`)：$$V_{\text{out}} = 0.6\text{ V} \times \left(1 + \frac{100\text{ k}\Omega}{49.9\text{ k}\Omega}\right) = 1.802\text{ V}$$（供 RGMII 1.8V IO、WiFi `VDDIO`、音频 `CODEC_VCC1V8` 与看门狗逻辑）。
- **05 电源管理板 `U1 TPS54202`（3.3V Buck）**：
  - 反馈电压：$$V_{\text{out}} = 0.596\text{ V} \times \left(1 + \frac{R_3 + R_6}{R_7}\right) = 0.596 \times \left(1 + \frac{49.9\ \Omega + 100\text{ k}\Omega}{22.1\text{ k}\Omega}\right) \approx 3.29\text{ V}$$（在 3.3 V ±1% 容差内）。
  - `EN` 欠压分压：`R2=510 kΩ` / `R5=100 kΩ`，12V 下 `V_EN ≈ 1.97 V > 1.25 V` 开启门限。
- **02 热脉动主控板 `U13 TPS563201`（12V → 5V Buck）与双路加热/OTP 链路**：
  - 5V Buck 反馈电压：$$V_{\text{out}} = 0.768\text{ V} \times \left(1 + \frac{R_{87}}{R_{89}}\right) = 0.768 \times \left(1 + \frac{54.9\text{ k}\Omega}{10\text{ k}\Omega}\right) \approx 4.98\text{ V}$$，后级经 `U14`/`U15` (`TLV70233DBVR`) 分别输出数字 `+3.3V_D` 与模拟 `+3.3V_A`，`L1`/`C8` 为 STM32 `MCU_VDDA` 独立磁珠滤波。
  - 双路加热驱动（`U4`/`U5 TPS92200`）：$$I_{\text{out}} = \frac{V_{\text{FB}}}{R_{26/27}} = \frac{0.099\text{ V}}{0.068\ \Omega} \approx 1.46\text{ A}$$；硬件自锁过温保护（`U6`/`U7 LM2903`）：过温翻转基准 $$V_{\text{trip}} = 3.3\text{ V} \times \frac{4.7\text{ k}\Omega}{10\text{ k}\Omega + 4.7\text{ k}\Omega} \approx 1.055\text{ V}$$，自锁比较基准 `1.65 V`。
- **03 按键开关板背光 LED（`R1–R4` + `D1–D4`）**：
  - 按 BOM `Value=15 kΩ` 计算：$$I_{\text{ch}} = \frac{12\text{ V} - 3.0\text{ V}}{15\text{ k}\Omega} = 0.60\text{ mA/路}$$（总计 `2.4 mA`），单电阻功耗 `5.4 mW << 62.5 mW`（0402 额定）。
- **06 状态灯板功耗预算（51× WS2812B）**：
  - 单颗 WS2812B 典型显示电流 ~`15 mA`（51 颗合计 ~`0.76 A`），全白满亮可达 `30–50 mA/颗`（`1.5–2.5 A`），须由固件限流保护 `GH1.25` 端子（1.0 A/pin）。

---

## 5. 正向验证范围与 KiCad 10.0 使用说明

### 已正向验证项（Positively Verified）
- 全部 6 个工程、18 张原理图已通过 `kicad-cli sch erc --severity-all --exit-code-violations`（全部 `rc=0`，0 错误、0 警告）。
- 全部 6 个工程已通过独立 S-expr 结构分析器 `kicad_agent_analyzer.py`（全部 `PASS`：0 重复位号、0 缺失本地封装、0 缺失 MPN、0 悬空 `PWR_FLAG`、0 网表器件数差异）。
- 全部 6 个工程已通过 `pcb-design-skill` `project_report.py` 与 `run_drc.py` 双门禁（`6/6 status=needs_review`, `blockers=[]`, 0 DRC 错误、0 未连接项、0 原理图-PCB 一致性冲突）。
- 全部 6 份原理图导出 PDF（共 18 页，含 01 号板与 02 号板深/浅双主题各 7 页 PDF）已完成逐页人工视觉目检（Visual Review），确认无文字重叠、无图框裁切、无错连/断线。
- 工作区 `02_Hardware/01_EDA_Projects/` 卫生检查确认 0 临时/残余文件。

### KiCad 10.0 打开与后续改版指引
1. 使用 KiCad `10.0.9` 直接打开各板子目录下的 `*.kicad_pro`，系统通过 `${KIPRJMOD}` 自动加载项目本地 `libs/9C_B0x.kicad_sym` 与 `libs/9C_B0x.pretty/`，无需全局库配置。
2. 改版时在原理图中修改器件/参数/连线后，可直接执行 `F8`（从原理图更新 PCB）与 `B`（重填铜皮），随后复跑 ERC 与 DRC 即可保持 100% 同步。
