# OpenFIRE-Firmware (RP2040) · xShooterGun DIY 改动说明

- **文档版本**：v1
- **日期**：2026-07-16
- **构建标识（XSHOOTERGUN_FW_BUILD）**：`20260626-1`
- **本 fork 基线**：`upstream = TeamOpenFIRE/OpenFIRE-Firmware`
- **我方仓库**：`origin = drsonic192/OpenFIRE-Firmware`，分支 `diy-main`
- **说明范围**：本文件记录 **drsonic192 fork（diy-main）相对上游所做的全部 xShooterGun DIY 改动**。这些功能最早在 RP2040 上开发验证，随后整体移植到 ESP32-S3（见 `OpenFIRE-Firmware-ESP32/docs/`）。后续新增改动请在 `docs/` 下按「日期+版本号+说明」追加文档。

> 说明：本阶段主线已转向 ESP32-S3，RP2040 分支保留这批 DIY 成果作为迁移源与对照基线。

---

## 一、DIY 功能开关（`OpenFIREmain/OpenFIREDefines.h`）

| 宏 | 作用 | 默认 |
| --- | --- | --- |
| `XSHOOTERGUN_LED_GROUPS` | 逻辑灯组（区间染色 / 进度 / 闪烁 / 呼吸），替代上游整条 RGB | 启用 |
| `XSHOOTERGUN_OLED_CUSTOM` | 自定义单色 OLED 图元引擎（`O*` 协议） | 启用 |
| `XSHOOTERGUN_FW_BUILD` | 固件构建标识，供上位机 docked 命令 `0xD2` 读取确认「刷没刷对」 | `20260626-1` |
| `XSHOOTERGUN_LED_GROUP_SHOW_OFF` | 验证开关：灯组只更新缓冲不 `show()`，排查灯带刷新卡顿 | 关闭 |

## 二、自定义单色 OLED 引擎（新增 `OpenFIREoledcustom.cpp/.h`）

- 通用图元引擎（架构 D）：弹药 / 生命 / 进度条 / 图标 / 帧动画 / 文字 / 离屏联动。
- 上位机通过 `OC`(定义元素)/`OE`(设值)/`OB`(上传位图)/`OM`(帧动画) 协议下发布局与数据。
- `ExecRunMode` 中接入：`irPosUpdateTick` 分支调 `ProcessOffScreen`（离屏联动），显示分支调 `RenderIfDue`。

## 三、逻辑 LED 灯组（`OpenFIRElights.cpp` / `OpenFIREserial.cpp`）

- 灯组部件：区间染色、进度、闪烁、呼吸动画。
- 上电即把整条外接灯带清零并 `show()` 一次：修复 `customLEDstatic==0` 时 WS2812/WS2815 上电保持随机色，直到上位机首条命令才正常的问题。

## 四、USB / HID 稳定性

- **HID 上报有界超时（`libraries/TinyUSB_Devices/TinyUSB_Devices.cpp`）**：原各 `report()` 用 `while(!usbHid.ready()) yield()` 无限忙等；主机停止取报告（切前台 / DirectInput 释放 / 枚举异常）时会把 core 轮询循环卡死 → 整枪冻结需拔线。改为 `OF_WaitHidReady()` 有界超时（默认 5ms），超时返回 false、由调用方放弃本帧（保留 `newReport`，下 tick 重试）。
- **`SendReports(true)`（`OpenFIREmain.ino`，两处 USB 轮询点）**：每帧刷新所有脏报告，防持续变化的鼠标报告饿死键盘/手柄导致扳机失效。

## 五、串口协议扩展（`OpenFIREserial.cpp`）

- OLED：`OC/OE/OB/OM` 命令解析与执行。
- LED 灯组命令解析、执行与复位。
- docked 扩展查询：`0xD0` OLED 运行时状态、构建标识查询、OLED 自定义元素表 Dump。

---

## 差异提示（RP2040 vs ESP32-S3）

- ESP32 版额外含：ESP-NOW 无线 + dongle、单色 OLED 的 LovyanGFX 渲染优化（`startWrite/endWrite` 合并推送、`clearW` 修复、`needFullRedraw` 去抖）、`Serial.enableReboot(false)` 根治关软件换 COM 号。详见 `OpenFIRE-Firmware-ESP32/docs/`。
- 两版功能开关与协议保持一致，xShooterGun 上位机同时兼容 RP2040 与 ESP32-S3。
