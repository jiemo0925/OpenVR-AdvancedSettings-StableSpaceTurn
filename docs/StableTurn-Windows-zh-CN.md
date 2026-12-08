# OVRAS 6.2.3 Stable Turn & Ankle Stabilizer · Windows x64

## 一键安装与彻底还原

1. 退出 OVRAS、SteamVR 和 Steam，把 ZIP 完整解压到 Steam 安装目录之外。
2. 双击 **Install-StableST.cmd**。脚本会自动：
   - 定位 Steam 的原生 OVRAS 6.2.3 目录并保留原始备份（`OVR_AdvancedSettings.stableST-backup`）；
   - 写入 StableST 程序文件与 SteamVR 伴生脚踝稳像驱动（`drivers/stablest_ankle`）；
   - 自动调用 SteamVR `vrpathreg.exe` 注册伴生驱动（兼容 `openhouse` 与原版 `lighthouse`）。
3. 从 Steam 或 SteamVR 启动 OVRAS 即可使用。
4. 如需彻底还原为原生 OVRAS 6.2.3：退出三个程序并双击 **Restore-Original-OVRAS.cmd**，脚本会自动反注册伴生驱动并还原备份目录。

支持自定义目录参数：`.\Install-StableST.cmd -InstallPath "你的 OVRAS 安装目录"`，安装与还原均支持 `-Preview` 预览。

## 独立界面：Stable Turn

左侧导航栏已新增独立的 **Stable Turn** 页面，集中管理：

### 1. Stable Turn（按住）与 OneClick（一键定角）
- **Stable Turn (°/s)**：按住转向速度（默认 90°/s），SteamVR Motion 绑定 `Stable Turn Left / Right`。
- **OneClick angle (°)** & **Duration (s)**：按下一次转过的总角度与耗时（默认 90° / 1s），绑定 `OneClick Turn Left / Right`。

### 2. 脚踝稳像（Ankle Stabilizer · Driver Hook）
通过 SteamVR 驱动层在提交给 VRChat 之前修正脚部 Tracker 水平偏航（保留完整 Pitch/Roll 抬脚动作，兼容 `openhouse` 与原版 `lighthouse`；原理上不依赖模型动画与约束，实际联机观感请结合自身网络与环境实机验证）：

- **驱动与追踪器状态条**：实时显示 `Driver Active` 与已识别的 `Waist / L / R` 追踪器及当前修正角。
- **手动指定追踪器（Tracker Assignment）**：
  - 默认按 SteamVR「管理追踪器」角色自动识别；也可点击 **Select...** 手动指定腰部、左脚、右脚追踪器（按序列号持久化保存，随时可点 **Auto** 切回自动）。
  - 打开选择弹窗（或手动勾选 **Show Tracker Model & Status Labels in VR**）时，VR 中每颗追踪器上方都会实时浮现面向头显的 3D 标签卡，显示 **型号、序列号、电量、追踪状态与当前角色**；在下拉框切换设备时，对应物理追踪器上的卡片会高亮放大并标出预览框，低头一眼就能准确认出。
- **4 种触发源（可自由组合勾选）**：
  - **StableTurn / OneClick**：与按住转向及一键定角转向精准同帧联动；
  - **Smooth Turn**：绑定原生平滑转向；
  - **Space Turn (Hand)**：绑定原生手拧空间旋转；
  - **Auto-Detect Pure Horizontal Space Yaw**：自动检测任意纯水平空间旋转（存在俯仰/滚转或空间倾斜时自动抑制，防止误触）。
- **锁脚策略（Lock Foot）**：
  - **Same Side**（默认）：空间向左转只锁左脚、向右转只锁右脚；
  - **Opposite Side**：反向单脚锁定；
  - **Both Feet**：双脚同时锁定。
- **防偏差算法（Mode）**：
  - **Combo: Damping + Lift Unlock**（推荐）：旋转中相对腰部高阻尼滤平晃动并悄悄消化偏差，结束后踩地脚锁死不打滑、抬脚腾空空中无感归位，停步超时自动缓归；
  - **Lift-Gated Lock Only**：纯硬锁 + 抬脚门控归位；
  - **Low-Pass Damping Only**：纯相对腰部高阻尼滤波。
- **手感微调**：支持调节阻尼常数 `τ (s)`、角速度自适应阻尼（`Speed-Adaptive`）、停步保底超时、抬脚离地高度阈值（cm）及自动检测触发角速度阈值（°/s）。
