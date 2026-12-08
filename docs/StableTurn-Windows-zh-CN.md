# OVRAS 6.2.3 Stable Turn · Windows x64

## 安装和还原

1. 退出 OVRAS、SteamVR 和 Steam，把 ZIP 完整解压到 Steam 安装目录之外。
2. 双击 **Install-StableST.cmd**。脚本自动定位 Steam 库并替换程序文件。首次切换时会保留原安装目录。如果旁边已有 `OVR_AdvancedSettings.stableST-backup` 或 `OVR_AdvancedSettings.steam-backup`，脚本会复用该备份。
3. 从 Steam 或 SteamVR 启动 OVRAS。要回到备份版本，退出三个程序并双击 **Restore-Original-OVRAS.cmd**。支持旧 Qt 5 版和新版 Qt 6 版备份。

脚本只切换程序文件。SteamVR 绑定和 OVRAS 的 AppData 设置由两个版本共用。如需指定目录，可在解压目录运行 `.\Install-StableST.cmd -InstallPath "你的 OVRAS 安装目录"`。安装和还原都支持 `-Preview`。

## 分开设置转向

打开 **Rotation Settings → Stable Turn and OneClick**。

- **Stable Turn (°/s)** 控制按住转向的速度，默认 90°/秒。SteamVR 的 **Motion** 中绑定 **Stable Turn Left / Right**。
- **OneClick angle (°)** 控制按下一次转过多少度，**Duration (s)** 控制完成这一角度用几秒。默认 90°、1 秒。SteamVR 的 **Motion** 中绑定 **OneClick Turn Left / Right**。按下后松开，转向继续到目标角度。

两套绑定可以同时使用，同向转角叠加，反向按各自的速度抵消。重置偏移或 SteamVR 重定位会取消当前 OneClick。

从旧 Stable Turn 升级时，两个动作的绑定名称和路径沿用旧版。首次启动将旧的「速度 × 时长」保存为 OneClick 角度，以保留旧版的单击转角。之后修改 Stable Turn 速度时，OneClick 角度保持独立。OneClick 的角度和时长在按下时取值，调整会用于下一次按键。
