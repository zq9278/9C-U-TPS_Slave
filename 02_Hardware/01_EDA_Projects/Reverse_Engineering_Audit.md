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
   - 本板无原始 IPC 网表，电气连接由 50 µm 4 层光栅反推并交叉校验固件 `.ioc`。发板前必须逐点核对：
     - **硬件独立过温保护（OTP）**：`U6`/`U7` (`LM2903DGKR`) 比较器分压网络、`U8`/`U9` (`TLV9051IDBVR`) 放大链路及 `Q1`/`Q2`/`Q7–Q14` 硬件切断/耗材熔断回路，确保在 MCU 死机或单一故障下仍满足患者接触温度上限（`≤ 44.5 °C`）。
     - **双路恒流加热驱动**：`U4`/`U5` (`TPS92200D2DDCR`) 检流电阻 `R26`/`R27` (`68 mΩ`) 额定功率与热耗散，以及 `U3` (`ADS1248IPWR`) 24 位 PT1000/RTD 测温滤波网络中编号为 `NET_xxx` 的中间节点参数。
     - **DNP 空贴与机壳地**：核实 `C1`、`R1`、`R46`、`R47` 空贴状态及 `CHASSIS_GND` 的 EMC/安规接法。
3. **【P1 高风险 / 电源电流余量】06 状态装饰灯板 (`101004000399`)**
   - 51 颗 `XL-1010RGBC-WS2812B` 全白满亮峰值电流可达 `1.5–2.5 A`（典型动画约 `0.76 A`），而板载入口 `CN1` (`WAFER-GH1.25-3PLB`) 典型单针额定电流为 `1.0 A`。**必须在固件中对 LED 亮度/占空比设硬件安全上限，或评估升级供电端子线径**。
   - 贴片前核对 51 颗 1010 封装灯珠 1 脚丝印缺口方向与旋转角。
4. **【P1 高风险 / 高速 SI、医疗隔离与制板工艺】01 RK3576 核心板底板 (`101004000309`)**
   - 核验 4 层叠层 `JLC04161H-7628` 下 USB2/USB3 (`90 Ω`)、eDP/RGMII (`100 Ω`) 差分阻抗控制要求。
   - 核验以太网隔离变压器 `L4` (`350 uH`) 及 `J_ETH1` (`RJ45`) 对外部医院网络的隔离耐压（IEC 60601-1 `1.5 kVrms` SIP/SOP 要求）。
   - 原板 `EARTH2` 边沿屏蔽环距板边 `0.091 mm`（已按 `0.085 mm` 还原匹配），建议后续改版内缩至 `≥ 0.25 mm`；确认 86 处紧凑过孔 `hole_to_hole`（最小 `0.226 mm`）符合目标板厂工艺。
   - 同步 10 个规范化重映射位号至新版生产 BOM/CPL（`1000M→J_ETH1`, `power_on/reset/load→SW_PWR1/SW_RST1/SW_LOAD1`, `L_AUDIO/R_AUDIO→J_LAUDIO1/J_RAUDIO1`, `1.8V/3.3v/5v/USB_5v→TP_*`）。
5. **【P2 中风险 / BOM 矛盾与上电时序】03 开关板 (`101004000313`) & 05 电源管理板 (`101004000333`)**
   - 03 号板原 BOM 中 `R1–R4` 的 `Comment` 为 `47K` 而 `Value` 为 `15K`（当前按 `15K` 建库，单路电流 `0.60 mA`），采购/改版前须以实板金样实测确认。
   - 05 号板核实 `U1 TPS54202` 启动门限 `EN` 分压（`R2=510k` / `R5=100k`）及 `CH1–CH3` 三路 12V 高边开关（`DTC143ZE → 120P03 PMOS`）感性负载浪涌电流。

---

## 2. 独立自动化证据汇总（ERC / 结构分析器 / PCB 双门禁分列报告）

严格遵循 `Seahan1/kicad-agent` 证据分离原则，以下将 **KiCad 10.0.9 官方 ERC**、**独立 S-expr 结构分析器（`kicad_agent_analyzer.py`）** 与 **`pcb-design-skill` 双门禁（`project_report.py` + `run_drc.py`）** 分列报告：

| 序号 | 工程名 / 物料号 | 页数 & 图幅 | 器件 / 网络 / 导线数 | **KiCad ERC (`--severity-all`)** | **Analyzer 结构检查 (`kicad_agent_analyzer.py`)** | **PCB DRC & 一致性 (`--refill-zones --schematic-parity`)** | **`pcb-design-skill` 门禁** |
| :---: | :--- | :--- | :---: | :---: | :--- | :--- | :---: |
| **01** | `RK3576_BaseBoard_V03`<br>`101004000309` (4L) | 6 页<br>(A4 + 2×A0 + 3×A1) | 406 / 509 / 1,676 | **rc=0**<br>0 err / **0 warn** | **PASS**: Dup=0, MissingFP=0,<br>**MissingMPN=0**, **FloatPwrFlag=0** | **0 err** (234 warn)<br>Unconn=**0**, Parity=**0** | **`needs_review`**<br>`blockers=[]`, `run_drc=0` |
| **02** | `ThermalPulsation_Main_V03`<br>`101004000311` (4L) | 5 页<br>(A4 + A0 + 3×A1) | 274 / 188 / 1,023 | **rc=0**<br>0 err / **0 warn** | **PASS**: Dup=0, MissingFP=0,<br>**MissingMPN=0**, **FloatPwrFlag=0** | **0 err** (8 warn)<br>Unconn=**0**, Parity=**0** | **`needs_review`**<br>`blockers=[]`, `run_drc=0` |
| **03** | `Switch_Board_V01`<br>`101004000313` (2L) | 1 页 (A4) | 10 / 12 / 22 | **rc=0**<br>0 err / **0 warn** | **PASS**: Dup=0, MissingFP=0,<br>**MissingMPN=0**, **FloatPwrFlag=0** | **0 err** (**0 warn**)<br>Unconn=**0**, Parity=**0** | **`needs_review`**<br>`blockers=[]`, `run_drc=0` |
| **04** | `StopRelay_Board_V01`<br>`101004000317` (2L) | 1 页 (A4) | 6 / 10 / 43 | **rc=0**<br>0 err / **0 warn** | **PASS**: Dup=0, MissingFP=0,<br>**MissingMPN=0**, **FloatPwrFlag=0** | **0 err** (13 warn)<br>Unconn=**0**, Parity=**0** | **`needs_review`**<br>`blockers=[]`, `run_drc=0` |
| **05** | `PowerManage_Board_V01`<br>`101004000333` (2L) | 1 页 (A3) | 66 / 55 / 198 | **rc=0**<br>0 err / **0 warn** | **PASS**: Dup=0, MissingFP=0,<br>**MissingMPN=0**, **FloatPwrFlag=0** | **0 err** (52 warn)<br>Unconn=**0**, Parity=**0** | **`needs_review`**<br>`blockers=[]`, `run_drc=0` |
| **06** | `StatusLight_Board_V01`<br>`101004000399` (2L) | 1 页 (A3) | 106 / 57 / 421 | **rc=0**<br>0 err / **0 warn** | **PASS**: Dup=0, MissingFP=0,<br>**MissingMPN=0**, **FloatPwrFlag=0** | **0 err** (199 warn)<br>Unconn=**0**, Parity=**0** | **`needs_review`**<br>`blockers=[]`, `run_drc=0` |
| **合计** | **6 个独立 KiCad 10.0.9 工程** | **15 页原理图** | **868 / 831 / 3,383** | **6/6 rc=0**<br>**0 err / 0 warn** | **6/6 PASS (`KA_ANALYZER_RC=0`)** | **6/6 0 err / 0 unconn / 0 parity** | **6/6 `needs_review`** |

> [!NOTE]
> **较上一轮重构的核心提升（`Seahan1/kicad-agent` 专项重绘成果）**
> 1. **严格零 ERC 警告（8 → 0）**：修复 `kicad_re_lib.py` 继承符号抽取逻辑（完整保留 `(extends "...")` 父符号的 `pin_names`、`exclude_from_sim`、`in_bom`、`on_board`、`in_pos_files`、`duplicate_pin_numbers_are_jumpers` 头部属性），彻底清零全部 8 处 `AO3400A` `lib_symbol_mismatch` 告警。
> 2. **零悬空 `PWR_FLAG`**：将全部 6 块板的 `PWR_FLAG` 直接挂接在物理电源入口端子/电感/母线有效导线上（如 05 号板 `P1`/`L1`、06 号板 `CN1`、02 号板 `+12V`/`+5V`/`GND`、01 号板 `GND`），彻底消除孤立角落悬空 `PWR_FLAG`。
> 3. **引脚直挂拓扑与功能分区框**：
>    - 全部 15 张原理图统一采用蓝色虚线功能框（`add_block_frame`）+ 蓝色工程设计/计算/安规备注（`add_note_box`）。
>    - 04 号板重构为 **100% 正交直连母线**（4 列垂直母线贯通 `P1`/`P2 → K1`/`K2 → P3`/`P4`，消除全部纯标签跳转）。
>    - 01/02 号板采用 `kicad_agent_sch.py` 引擎，所有多脚 IC 统一按 **顶部电源（上指）+ 底部 GND 总线（下指）+ 左右信号** 布局，串联阻容/保险丝/AC 耦合电容直接挂接在对应 IC 引脚上（如 `EDP_40P` 10 颗 eDP 耦合电容 `C240–C249`、`RTL8211F` 14 颗串联端接电阻、`SP3232` 16 颗串联电阻及电荷泵电容、`Q3–Q6` MOSFET 栅极电阻+下拉电阻+漏极续流二极管直连）。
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

- **05 电源管理板 `U1 TPS54202`（3.3V Buck）**：
  - 反馈电压：$$V_{\text{out}} = 0.596\text{ V} \times \left(1 + \frac{R_3 + R_6}{R_7}\right) = 0.596 \times \left(1 + \frac{49.9\ \Omega + 100\text{ k}\Omega}{22.1\text{ k}\Omega}\right) \approx 3.29\text{ V}$$（在 3.3 V ±1% 容差内）。
  - `EN` 欠压分压：`R2=510 kΩ` / `R5=100 kΩ`，12V 下 `V_EN ≈ 1.97 V > 1.25 V` 开启门限。
- **02 热脉动主控板 `U13 TPS563201`（12V → 5V Buck）**：
  - 反馈电压：$$V_{\text{out}} = 0.768\text{ V} \times \left(1 + \frac{R_{87}}{R_{88}}\right) = 0.768 \times \left(1 + \frac{54.9\text{ k}\Omega}{10\text{ k}\Omega}\right) \approx 4.98\text{ V}$$，后级经 `U14`/`U15` (`TLV70233DBVR`) 分别输出数字 `+3.3V_D` 与模拟 `+3.3V_A`。
- **03 按键开关板背光 LED（`R1–R4` + `D1–D4`）**：
  - 按 BOM `Value=15 kΩ` 计算：$$I_{\text{ch}} = \frac{12\text{ V} - 3.0\text{ V}}{15\text{ k}\Omega} = 0.60\text{ mA/路}$$（总计 `2.4 mA`），单电阻功耗 `5.4 mW << 62.5 mW`（0402 额定）。
- **06 状态灯板功耗预算（51× WS2812B）**：
  - 单颗 WS2812B 典型显示电流 ~`15 mA`（51 颗合计 ~`0.76 A`），全白满亮可达 `30–50 mA/颗`（`1.5–2.5 A`），须由固件限流保护 `GH1.25` 端子（1.0 A/pin）。

---

## 5. 正向验证范围与 KiCad 10.0 使用说明

### 已正向验证项（Positively Verified）
- 全部 6 个工程、15 张原理图已通过 `kicad-cli sch erc --severity-all --exit-code-violations`（全部 `rc=0`，0 错误、0 警告）。
- 全部 6 个工程已通过独立 S-expr 结构分析器 `kicad_agent_analyzer.py`（全部 `PASS`：0 重复位号、0 缺失本地封装、0 缺失 MPN、0 悬空 `PWR_FLAG`、0 网表器件数差异）。
- 全部 6 个工程已通过 `pcb-design-skill` `project_report.py` 与 `run_drc.py` 双门禁（`6/6 status=needs_review`, `blockers=[]`, 0 DRC 错误、0 未连接项、0 原理图-PCB 一致性冲突）。
- 全部 6 份原理图导出 PDF（共 15 页）已完成逐页人工视觉目检（Visual Review），确认无文字重叠、无图框裁切、无错连/断线。
- 工作区 `02_Hardware/01_EDA_Projects/` 卫生检查确认 0 临时/残余文件。

### KiCad 10.0 打开与后续改版指引
1. 使用 KiCad `10.0.9` 直接打开各板子目录下的 `*.kicad_pro`，系统通过 `${KIPRJMOD}` 自动加载项目本地 `libs/9C_B0x.kicad_sym` 与 `libs/9C_B0x.pretty/`，无需全局库配置。
2. 改版时在原理图中修改器件/参数/连线后，可直接执行 `F8`（从原理图更新 PCB）与 `B`（重填铜皮），随后复跑 ERC 与 DRC 即可保持 100% 同步。
