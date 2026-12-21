# 9C-U-TPS Project Directory Guide

Medical device embedded project workspace structured around ISO 13485 (DHF/DMR), IEC 62304, and IEC 60601 / YY 9706 workflows.
All folder names use ASCII English without spaces to ensure full compatibility with embedded toolchains (Keil/IAR/GCC/CMake), EDA (Altium/Cadence/KiCad), and CAD tools.

## Directory Structure

| Folder | Subfolders | Purpose / 对应内容 |
| :--- | :--- | :--- |
| `00_Project_Mgmt` | *(flat)* | Schedule (WBS), meeting minutes, kickoff decks, project contacts / 项目计划、会议纪要、沟通记录 |
| `01_Design_Dev` | `01_Requirements`<br>`02_Design_Specs`<br>`03_Risk_Mgmt`<br>`04_VV_Traceability`<br>`05_Reviews_ECN` | **DHF 设计开发文档**<br>PRD/SRS/HRS、系统/软硬件架构与通信协议、ISO 14971/FMEA、验证确认(V&V)与追溯矩阵、评审与工程变更(ECN/ECO) |
| `02_Hardware` | `01_EDA_Projects`<br>`02_Outputs_BOM`<br>`03_Test_Debug` | **硬件工程**<br>原理图/PCB源工程、打样输出(PDF原理图/BOM/Gerber/坐标)、电路计算/调试波形/改板日志 |
| `03_Software` | `01_Firmware`<br>`02_Host_Tools`<br>`03_Releases`<br>`04_Test_Quality` | **软件与固件**<br>嵌入式固件（当前已集成 `01_Firmware/9C-U-TPS_Slave`）、上位机与调试脚本、发布包(hex/bin/elf + Release Notes)、单元测试/静态分析(MISRA) |
| `04_Mechanical` | `01_3D_Models`<br>`02_2D_Drawings`<br>`03_Harness_Label` | **结构与外观 (3D/2D)**<br>STEP/IGS/整机与PCBA装配体、DWG/DXF/板框限高图、线束/接插件/面板丝印与标签 |
| `05_Vendor_Modules` | `01_Datasheets`<br>`02_Modules_SDK`<br>`03_Certificates` | **供应商与模块资料**<br>器件规格书/参考手册/勘误表、外购模块(电源/屏/传感器/无线)与原厂SDK、关键件安规认证(UL/TUV/CQC/RoHS) |
| `06_Compliance_Test` | `01_Submission_Docs`<br>`02_Safety_EMC`<br>`03_Env_Reliability`<br>`04_SW_Testing` | **送检与注册检验**<br>产品技术要求(PTR)/关键件清单(CCL/CDF)/说明书、安规(60601/9706)与EMC摸底整改及报告、环试/可靠性、软件评测与网络安全 |
| `07_Production` | `01_Release_Package`<br>`02_Flashing_Calib`<br>`03_Test_Fixtures`<br>`04_Pilot_Issues` | **生产与工艺 (DMR)**<br>冻结生产受控包、量产烧录文件与校准SOP、产测工装/治具软硬件及指导书、试产总结与不良分析(FA) |
| `08_Company_Proprietary` | `01_Templates_Specs`<br>`02_Proprietary_Data`<br>`03_Internal_Tools` | **公司私有格式与内部体系**<br>公司QMS模板与内部规范、私有/加密格式及PLM/ERP导出数据、公司内部专用工具与公共库 |
| `99_Archive` | *(flat)* | Superseded major versions and obsolete phase backups (e.g. `2026-12_EVT_Old/`) / 历史大版本归档 |

## Naming & Version Conventions (命名规范)

1. **File naming**: `9C-U-TPS_<Module>_<DocType>_V<Major>.<Minor>_<YYYYMMDD>.<ext>`
   - Example: `9C-U-TPS_MainBoard_SCH_V1.0_20261221.pdf`
   - Example: `9C-U-TPS_Slave_FW_V1.0.0_20261221.hex`
2. **Board / Phase grouping**: Create sub-folders only by **board name or hardware revision** when multiple boards exist (e.g., `02_Hardware/01_EDA_Projects/MainBoard_V1.0/`).
3. **Avoid duplicate "final" copies**: Move obsolete drafts to `99_Archive` instead of naming files `_final_v2_new`.
4. **Source code**: Keep firmware/tools under `03_Software/01_Firmware` and `03_Software/02_Host_Tools`, and place formally released build artifacts in `03_Software/03_Releases` and `07_Production/01_Release_Package`.
