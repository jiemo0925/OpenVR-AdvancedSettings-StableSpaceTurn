# OVRAS 6.2.3 脚踝稳像复审交接

本轮复审日期为 2026-12-08。Windows x64 Release 构建和 CTest 2/2 通过，标准安装产物包含伴生驱动。常规安装和还原通过隔离测试。额外测试复现了 4 项问题，其中 1 项涉及安装回滚，3 项涉及脚部姿态或 Space Turn 稳像保持。

## 审查范围

- 工作树为 `F:/PROJECT/GptWorkHub/OVRAdvanceSettings/build/upstream-stableST-6.2.3`，分支为 `stableST-6.2.3`，已提交基线为 `56306ec79dba8b12e6875c4555c205f11cda375e`。本轮复审的是该基线之上的本地修正。
- 交接代码时使用此工作树的完整副本。驱动、共享滤波、部分 QML 和新测试仍有未跟踪文件，仅提供 `git diff` 会遗漏它们。
- [首次审查交接](StableTurn-AnkleStabilizer-Review-zh-CN.md) 保留了功能结构、初始问题及原始复现。本文记录修复后的状态。

## 首轮五项复查

| 首轮发现 | 本轮结果 | 依据 |
| --- | --- | --- |
| Windows CI 安装产物缺驱动 | 通过 | `cmake --install` 后核对了 DLL、`driver.vrdrivermanifest` 和 `default.vrsettings` |
| 安装和还原失败后状态不一致 | 部分通过 | 正常安装和还原、缺失驱动、首次注册失败、反注册失败均验证。更新时若旧注册恢复也失败，仍会误报，见问题 1 |
| 腰部 Tracker 失效时仍锁脚 | 通过离线回归 | 只有存在有效且未超过 250 ms 的腰部样本时才锁脚。新增测试覆盖缺失、失效、重连和更换设备 |
| 姿态变化与预测偏航角速度不一致 | 同频用例通过 | 组合阻尼和硬锁的同频测试通过。异步腰脚采样仍可引发振荡，见问题 3 |
| Space Turn 舒适度跳帧打断稳像 | 固定间隔用例通过 | 固定更新间隔下保持有效，松开及收到追踪失效时会清除。更新间隔变化仍可提前清除，见问题 4 |

## 本轮发现

行号对应复审时的工作树快照。后续编辑后可按函数名定位。

### 1. P2｜更新失败时可能误报回滚成功

- **复现**　隔离环境预置一份已安装的 StableST、原版备份和 1 条旧驱动注册。使用模拟 `vrpathreg.exe` 允许 `removedriver` 成功，让新版的 `adddriver` 和回滚时旧版的 `adddriver` 都返回退出码 3。
- **实际**　安装脚本退出码为 1，旧应用目录恢复，旧驱动注册项从 1 条变成 0 条。错误正文仍显示 `cleanly rolled back to previous state`。
- **原因**　`Restore-PreviousDriverRegistrations` 丢弃注册与反注册命令的返回值，调用方也没有比较回滚后的注册列表。[Manage-StableST.ps1](../installer/Manage-StableST.ps1) 第 179–200、345–354 行。
- **验收**　覆盖升级失败后旧注册恢复成功，以及旧注册恢复再次失败。比较目录、备份和注册项，恢复不完整时应准确报告剩余状态及备份位置。

### 2. P2｜脚部 Tracker 恢复时沿用丢失前的姿态

- **复现**　左右脚任取一侧，使用硬锁并保持 OVRAS 心跳与腰部追踪有效。让该脚约 0.33 秒没有有效样本，再以原设备索引送入偏航相差 `60°` 的首个有效姿态。本轮使用驱动协调器离线复现，将失效期间的脚部样本跳过，以对应驱动直接透传无效姿态的分支。
- **实际**　首个有效样本出现 `−60°` 修正，提交的预测偏航角速度达到 `−600°/s`。头显中的表现待验证。
- **原因**　无效脚部样本不会通知协调器丢弃参考。恢复后滤波器根据失效前的姿态计算偏航差，时间差还会被限制在 0.1 秒以内。[driver_stablest_ankle.cpp](../driver/driver_stablest_ankle.cpp) 第 184–188 行，[AnkleYawFilter.h](../shared/AnkleYawFilter.h) 第 229–254、564–580 行。
- **验收**　覆盖显式失效和长时间无样本两种情况。对同设备索引的恢复重新建立姿态和采样时间参考，确认首个恢复样本不会把失效期间的转角当作单次运动。

### 3. P2｜腰、脚采样不同频时预测速度振荡

- **复现**　硬锁模式，腰和脚都以 `30°/s` 匀速偏航，腰部以 45 Hz 提交、脚部以 90 Hz 提交。每个腰部样本先于同一时刻的脚部样本处理。
- **实际**　连续 6 个脚部样本的预测偏航角速度为 `60, 0, 60, 0, 60, 0°/s`。这是离线合成数据，实机频率组合与观感待测。
- **原因**　每个脚部样本一次性取走累计的腰部偏航。腰部没有新样本时该增量为零，收到新样本时增量包含两个脚部间隔。[AnkleYawFilter.h](../shared/AnkleYawFilter.h) 第 481–503、564–604 行。
- **验收**　用带时间戳的腰部参考计算各脚部采样区间内的偏航。增加 45/90 Hz、非整倍数和带抖动的采样用例，对照脚部输出姿态与预测速度，并保留同频、腰部失效和延迟恢复的覆盖。

### 4. P2｜更新间隔变长时 Space Turn 保持提前结束

- **复现**　配置跳过 9 帧，对应舒适度 3。用 `9 ms` 的更新间隔送入一次有效手部转向来建立方向。后续 9 个跳过帧都用 `22 ms`，保持按住并保持追踪有效，然后送入下一个有效手部样本。
- **实际**　保持状态在第 7 个跳过帧清除，直到下一次采样才恢复。
- **原因**　保持时长按触发那一帧的间隔估算，后续用各帧实际间隔扣减，较慢的更新可以在下一预定采样前耗尽计时。[AnkleYawFilter.h](../shared/AnkleYawFilter.h) 的 `SpaceTurnLatch::update()`，第 687–729 行。
- **验收**　持续转向时，预定跳过的帧不会造成短暂释放。还应验证实际松开、追踪失效和真正停止转动时能按预期清除。

## 如何重跑验证

使用本机现有 Windows x64 Release 构建目录 `F:/PROJECT/GptWorkHub/OVRAdvanceSettings/build/stableST-6-review-build`，或从 6.2.3 工作树按 [构建指南](building.md) 创建 Release 构建。配置时启用 `BUILD_TESTING`，使用新的安装输出目录。

```powershell
$buildDir = 'F:/PROJECT/GptWorkHub/OVRAdvanceSettings/build/stableST-6-review-build'
$installDir = Join-Path $buildDir ('review-install-' + [guid]::NewGuid().ToString('N'))
cmake --build $buildDir --config Release
ctest --test-dir $buildDir -C Release --output-on-failure
cmake --install $buildDir --config Release --prefix $installDir
Get-ChildItem (Join-Path $installDir 'bin/drivers/stablest_ankle') -Recurse -File
```

- **已通过的测试**　[stable_turn.cpp](../test/stable_turn/stable_turn.cpp)、[ankle_filter_test.cpp](../test/stable_turn/ankle_filter_test.cpp) 已纳入 CTest。两者均通过。
- **安装测试约束**　测试应使用临时安装目录、隔离的 `LOCALAPPDATA` 和模拟的 `vrpathreg.exe`。核对退出码、目标应用版本、备份和 `openvrpaths.vrpath`，避免只根据命令输出判断结果。
- **待实机验证**　用实际 Tracker 测腰和脚的更新频率、追踪恢复和观感。用原版 Lighthouse 与 `openhouse` 分别验证驱动加载及退出，并在 VRChat 中验证本地与远端看到的全身追踪效果。
- **建议修复顺序**　先解决回滚结果判定与脚部追踪恢复，再处理异步采样与 Space Turn 保持，最后复测头显和 VRChat。
