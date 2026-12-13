# OVRAS 6.2.3 Stable Turn & Ankle Stabilizer · Windows x64

## 一键安装与彻底还原

1. 退出 OVRAS、SteamVR 和 Steam，把 ZIP 完整解压到 Steam 安装目录之外。
2. 双击 **Install-StableST.cmd**。脚本会自动：
   - 定位 Steam 的 OVRAS 目录。首次安装会备份原版到 `OVR_AdvancedSettings.stableST-backup`。升级会保留已有备份，也兼容以前的 `OVR_AdvancedSettings.steam-backup`。
   - 写入 StableST 程序文件与 SteamVR 伴生脚踝稳像驱动（`drivers/stablest_ankle`）；
   - 自动调用 SteamVR `vrpathreg.exe` 注册伴生驱动（兼容 `openhouse` 与原版 `lighthouse`）。
3. 从 Steam 或 SteamVR 启动 OVRAS 即可使用。
4. 要还原原版，退出三个程序并双击 **Restore-Original-OVRAS.cmd**。脚本会反注册伴生驱动并恢复原始备份。还原后的版本取决于备份，可能早于 6.2.3。可先用 `-Preview` 查看备份路径。

支持自定义目录参数：`.\Install-StableST.cmd -InstallPath "你的 OVRAS 安装目录"`，安装与还原均支持 `-Preview` 预览。

## 独立界面：Stable Turn

左侧导航栏已新增独立的 **Stable Turn** 页面，集中管理：

### 1. Stable Turn（按住）与 OneClick（一键定角）
- **Stable Turn (°/s)**：按住转向速度（默认 90°/s），SteamVR Motion 绑定 `Stable Turn Left / Right`。
- **OneClick angle (°)** & **Duration (s)**：按下一次转过的总角度与耗时（默认 90° / 1s），绑定 `OneClick Turn Left / Right`。

### 2. 脚踝稳像（Ankle Stabilizer · Driver Hook）
通过 SteamVR 驱动层在提交给 VRChat 之前修正脚部 Tracker 水平偏航（保留完整 Pitch/Roll 抬脚动作，兼容 `openhouse` 与原版 `lighthouse`；原理上不依赖模型动画与约束，实际联机观感请结合自身网络与环境实机验证）：

- **Tracker Driver** 根据腰脚追踪器实际使用的驱动手动选择。原版 Lighthouse 选 **SteamVR**（默认），OpenHouse 选 **OpenHouse**。选择会保存，下一次收到配置后生效。此选项只切换脚踝稳像的角速度坐标系，不安装或替换 SteamVR 驱动。
  - SteamVR 更新可能覆盖 OpenHouse。可在最近一次启动的 `Steam/logs/vrserver.txt` 中搜索 `openhouse` 和 `liblh session started`，确认实际加载情况。两种驱动均可能显示为 `lighthouse`。
  - 两个模式都使用有效的姿态时间偏移对齐腰脚采样。建议在静止时切换，分别测试抬脚、转向和松开归位。
- **驱动与追踪器状态条** 显示 `Driver Active` 与已识别的 `Waist / L / R` 追踪器及当前修正角。此状态只表示稳像伴生驱动的连接情况。
- **手动指定追踪器（Tracker Assignment）**：
  - 默认按 SteamVR「管理追踪器」角色自动识别；也可点击 **Select...** 手动指定腰部、左脚、右脚追踪器（按序列号持久化保存，随时可点 **Auto** 切回自动）。
  - SteamVR 和 OVRAS 可以先启动，追踪器随后按任意顺序开机。稳像服务运行时约每 0.5 秒重新扫描一次。已保存的设备离线时显示灰色序列号和 **Offline**，上线后自动显示白色型号及序列号。自动匹配成功的槽位会在设备名前显示 **Auto**。
  - 设备离线时打开选择框并直接确认，会保留原序列号。更换硬件、序列号改变时才需要重新选择。手动绑定不会按同型号替换，也不会改动 SteamVR 自身的角色配置。
  - 白色表示已匹配到在线设备。若选择框标记 **Lost**，说明当前姿态追踪还未就绪。**Driver Active** 单独表示伴生驱动连接状态。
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

### 脚踝修正上限

在 **Stable Turn → Ankle Stabilizer Tuning → Max Correction (°)** 调整实脚与虚拟脚之间允许的最大水平偏航差。范围为 10°～180°，步长 1°。首次使用或从固定上限版升级时默认为 90°。设置会保存，点击该行 **Reset** 可恢复 90°。想沿用旧版上限可选 65°。

此设置同时用于左右脚，适用于 SteamVR 和 OpenHouse。它只限制脚踝修正角，不改变 Stable Turn 转速、OneClick 转角或阻尼。锁定时下调上限，已超出新上限的修正会按每秒 90° 逐步收回，回正动作和阻尼也可以加快收回。调高上限不会补回之前被截掉的角度。

### 支撑脚回正

三种稳像模式都自动处理回正，左右脚各自计算。判断依据是脚相对腰部的水平转角，俯仰和横滚保持原样。

- 实脚转向虚拟脚时，每追近 1° 就减少 1° 修正。追上前虚拟脚保持相对腰部的朝向，追上后只有越过的部分能带动虚拟脚。松开或抬脚时也适用。
- 举例来说，身体转了 90°，阻尼使虚拟脚实际只转了 57°。实脚从 0° 回正到 57° 时，虚拟脚停在 57°，实脚继续转到 90° 时虚拟脚也到 90°。即使修正上限设为 90° 或更高，阻尼仍可能让支撑脚在转身时跟不满 90°。
- 回正中途停下后，按所选模式继续处理剩余偏差。松开锁定并抬脚，或踩地超过等待时间，都会继续平滑归位。相对转速不超过 1°/秒时，自动归位计时照常推进，以免追踪漂移导致脚始终无法解锁。
