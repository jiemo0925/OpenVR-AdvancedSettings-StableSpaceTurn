# OVRAS 6.2.3 脚踝稳像代码审查交接

审查日期为 2026-12-08。本文记录本地未提交改动的功能、问题、复现证据和实机验证缺口，可直接交给其他开发 AI 复审。

## 工作树与审查基线

| 项目 | 值 |
| --- | --- |
| 仓库根目录 | `F:/PROJECT/GptWorkHub/OVRAdvanceSettings` |
| 本次审查工作树 | `F:/PROJECT/GptWorkHub/OVRAdvanceSettings/build/upstream-stableST-6.2.3` |
| 分支 | `stableST-6.2.3` |
| 已提交基线 | `56306ec79dba8b12e6875c4555c205f11cda375e`，审查时与 `origin/stableST-6.2.3` 的本地跟踪引用一致 |
| 根目录工作树 | 旧版 `stableST`／OVRAS 5.8.17，有独立的历史未提交改动 |

脚踝稳像相关改动位于 6.2.3 工作树，其中 `driver/`、`shared/`、新增 QML、追踪器客户端及标签代码和新测试包含未跟踪项。交接代码时需要访问此工作树，或提供包含这些文件的完整副本。

```powershell
Set-Location 'F:/PROJECT/GptWorkHub/OVRAdvanceSettings/build/upstream-stableST-6.2.3'
git status --short --branch --untracked-files=all
git diff --stat
git diff
git ls-files --others --exclude-standard
```

## 新增功能与源码入口

| 功能 | 当前实现 | 从这里阅读 |
| --- | --- | --- |
| 独立设置页 | Stable Turn 和 OneClick 迁入侧栏 **Stable Turn** 页面。两套动作继续独立绑定，按住速度、单击总角度和单击时长独立设置 | [StableTurnPage.qml](../src/res/qml/stable_turn_page/StableTurnPage.qml)、[MoveCenterTabController.cpp](../src/tabcontrollers/MoveCenterTabController.cpp) 的 `updateStableTurn()` |
| 稳像触发 | Stable Turn／OneClick、Smooth Turn、手动 Space Turn 和纯水平转向检测。每次更新按上述顺序取首个满足条件的触发源，再按同侧、对侧或双脚策略生成指令 | [MoveCenterTabController.cpp](../src/tabcontrollers/MoveCenterTabController.cpp) 的 `updateAnkleStabilizer()` |
| 追踪器分配 | 自动模式检查 SteamVR 控制器类型字符串，手动模式按序列号指定腰部、左脚、右脚。选择器可在 VR 内显示设备标签 | [AnkleLockClient.cpp](../src/utils/AnkleLockClient.cpp)、[AnkleTrackerOverlay.cpp](../src/utils/AnkleTrackerOverlay.cpp)、[AnkleTrackerPickerDialog.qml](../src/res/qml/stable_turn_page/AnkleTrackerPickerDialog.qml) |
| 驱动与滤波 | Windows OVRAS 通过共享内存传递设备、指令和参数。伴生驱动在 `vrserver` 内拦截 `TrackedDevicePoseUpdated`，用相对腰部的偏航变化修正脚部朝向，保留脚部位置。支持阻尼、抬脚解锁及组合模式 | [StableSTAnkleIPC.h](../shared/StableSTAnkleIPC.h)、[AnkleYawFilter.h](../shared/AnkleYawFilter.h)、[driver_stablest_ankle.cpp](../driver/driver_stablest_ankle.cpp) |
| 安装与还原 | 在原有目录备份与切换流程中加入 SteamVR 外部驱动注册和反注册 | [Manage-StableST.ps1](../installer/Manage-StableST.ps1)、[Windows 安装指南](StableTurn-Windows-zh-CN.md) |

现有驱动通过替换虚函数表项拦截已有设备的姿态提交。SteamVR 的公开接口可参考 [Valve OpenVR 驱动文档](https://github.com/ValveSoftware/openvr/blob/master/docs/Driver_API_Documentation.md)。

## 审查发现

行号对应审查时的工作树快照。后续修改后可按函数名定位。

### P1｜Windows CI 安装产物缺少脚踝驱动

- **证据**　Windows Release 构建输出含驱动 DLL、`driver.vrdrivermanifest` 和 `default.vrsettings`。执行 `cmake --install` 退出码为 0，安装目录里却缺少三项文件。现有本地一键 ZIP 包含这三项。
- **定位**　[CMakeLists.txt](../CMakeLists.txt) 第 352–378 行将驱动复制到构建输出，第 627 行起定义安装规则。[Windows CI](../.github/workflows/build.yml) 第 96 行使用 `cmake --install`。
- **复审标准**　核对标准安装目录、CI 发布产物与一键 ZIP，确认各自包含 `drivers/stablest_ankle/` 下的三项必需文件。

### P1｜驱动注册和文件切换可能留下半完成状态

在隔离安装目录中使用模拟的 `vrpathreg.exe` 验证。测试仅使用临时目录内的 OpenVR 路径文件。

| 测试条件 | 实际结果 |
| --- | --- |
| 应用载荷有效，伴生驱动缺失 | 安装退出码为 0，目标目录切换到 StableST，驱动 DLL 缺失 |
| 驱动齐全，模拟 `adddriver` 返回 3 | 安装退出码为 1，新文件已替换到目标目录，原版备份仍在 |
| 有现存注册项，模拟 `removedriver` 返回 3 | 还原退出码为 0，输出显示已反注册，路径文件仍保留注册项 |

- **定位**　[Manage-StableST.ps1](../installer/Manage-StableST.ps1) 第 74–115 行处理驱动注册，第 181 行验证应用载荷，第 222–241 行切换目录后调用注册函数。
- **复审标准**　缺少必需文件时在切换目录前报错。注册操作失败时，检查退出码、应用目录、备份和驱动注册状态是否一致。回滚失败应明确报告实际状态及备份位置。

### P2｜腰部 Tracker 缺失或失效时仍会锁脚

- **证据**　驱动只以 OVRAS 心跳和脚部指令判断是否锁定。腰部时间戳用于限制相邻样本的间隔，锁脚时没有检查最近是否收到有效腰部姿态。纯滤波合成输入中，腰部偏航增量为 0 时，硬锁抵消了真实脚部的 `+20°` 偏航。实机断连的观感待验证。
- **定位**　[driver_stablest_ankle.cpp](../driver/driver_stablest_ankle.cpp) 第 242–260 行累计腰部偏航，第 285–312 行把腰部增量和锁定指令交给滤波器。
- **复审标准**　覆盖无腰部设备、失去有效追踪、断连、重连和更换设备。验证失效时停止以该设备为参考，恢复后重建参考并检查姿态连续性。

### P2｜脚部姿态与提交给 SteamVR 的预测角速度不一致

- **证据**　阻尼会逐步释放脚部偏航偏差。驱动在 `ActiveLock` 和 `PendingLift` 中把角速度的偏航分量直接替换成腰部速度。合成输入采用组合模式、关闭自适应、腰部静止、脚部持续转动 `30°/s`，修正后的脚部姿态变化接近 `29.8°/s`，驱动提交的预测偏航角速度为 `0°/s`。该差异可能造成脚部预测顿挫，头显中的效果待验证。
- **定位**　[AnkleYawFilter.h](../shared/AnkleYawFilter.h) 第 281–306 行计算锁定和阻尼，第 402–405 行定义稳像状态。[driver_stablest_ankle.cpp](../driver/driver_stablest_ankle.cpp) 第 338–373 行写入修正姿态和预测数据。
- **复审标准**　覆盖硬锁、阻尼及解除锁定，对照连续修正姿态的变化率与提交的预测数据，同时检查俯仰、滚转和位置。

### P2｜Space Turn 舒适度跳帧会打断稳像保持

- **证据**　此项来自代码路径检查。启用舒适度跳帧时，部分更新会跳过 `updateHandTurn()`。这些帧没有设置 `m_frameSpaceTurnActive`，即使转向手保持激活，也会立即清掉方向和 90 ms 保持计时。
- **定位**　[MoveCenterTabController.cpp](../src/tabcontrollers/MoveCenterTabController.cpp) 第 3345–3348 行记录采样，第 4120–4132 行决定跳帧，第 4182–4207 行处理方向保持。
- **复审标准**　覆盖舒适度为 0 和非 0 时的持续手拧、短暂停顿及松开。区分没有新样本、实际结束转向和追踪失效。

## 验证记录与待补测试

- **已通过**　Windows x64 Release 构建，含 Qt 6 界面和伴生驱动。手动编译并运行 [stable_turn.cpp](../test/stable_turn/stable_turn.cpp) 和 [ankle_filter_test.cpp](../test/stable_turn/ankle_filter_test.cpp)，两者通过。
- **测试入口**　`ctest -N` 列出 0 项。上述两套用例暂未注册进 CTest。
- **安装产物复测**　审查构建目录为 `F:/PROJECT/GptWorkHub/OVRAdvanceSettings/build/stableST-6-review-build`。执行 `cmake --install <构建目录> --config Release --prefix <新的临时目录>`，再检查产物内的 `drivers/stablest_ankle/` 及三项必需文件。
- **待实机验证**　原版 Lighthouse 与 `openhouse` 下的驱动加载、启停及 Tracker 重连，VRChat 全身追踪的本地效果、脚部顿挫和远端玩家看到的动作。安装指南里的「所有其他玩家 100% 可见」缺少实测证据。
- **审查范围**　本轮新增此交接文档。源码、真实 Steam 安装和远端分支保持原有状态。
