# CupDimpleStereo · 相机与手眼标定

本仓库是一个以 MIT License 开源的桌面标定工具，面向工业视觉开发者、机器人集成人员和实验室使用者。程序基于 C#、WinForms、.NET Framework 4.8、海康机器人 MVS SDK 和 OpenCvSharp，工程名与可执行文件名沿用 `CupDimpleStereo`。

![Platform](https://img.shields.io/badge/platform-Windows%20x64-0b6e6e)
![.NET](https://img.shields.io/badge/.NET%20Framework-4.8-512bd4)
![OpenCvSharp](https://img.shields.io/badge/OpenCvSharp-4.13.0-5c3ee8)
![License](https://img.shields.io/badge/license-MIT-green)

> 本工具用于标定，不是产线运行程序；不控制机器人运动。手眼模式先发送状态查询、关闭自动上送，再读取钱江控制器当前直角坐标位姿（`@A&`、`@A1&`、`@C2&`），不发送运动指令。
>
> **第一次使用？** 先看 [新手图文说明](新手图文说明.md)，里面有界面截图、编号标注和一步步操作说明。

## 功能

- **设备**：海康 GigE / USB3 相机枚举、按 SN 绑定左右相机、软触发/连续采集、曝光/增益、实时预览、测试图。
- **相机标定**：棋盘格单目内参、双目内外参、Q 矩阵、R1/P1/R2/P2 校正参数、立体校正预览、已有图片离线复算；可导出校正图、按视觉约定导出 `stereo_*.npz`、输入左右像素三角化到原始左相机坐标。
- **手眼标定**：眼在手 / 眼在手外；TSAI/PARK/HORAUD/ANDREFF/DANIILIDIS 及自动多初值；整板三维 / 联合重投影 / 闭式三种目标；留一验证；独立参考点 CSV 验证；变换验证支持相机三维点或左右像素，并可直接用 SDK 读取当前末端位姿计算目标基座坐标。
- **机器人**：钱江控制器只读 C2 直角坐标，E0 法兰 / E1 工具偏移合成。
- **数据**：OpenCV YAML（`calib.yml`、`mono.yml`、`handeye.yml`）和含角点的位姿记录（`handeye_poses.yml`）。
- **自检**：`--selftest` 合成数据自检；`--audit` 只读复算已有位姿。

## 快速开始

```powershell
# 1. 准备第三方 DLL（首次）
.\restore-libs.ps1

# 2. 编译
.\build.cmd Release

# 3. 启动
.\bin\x64\Release\CupDimpleStereo.exe
```

也可以使用 Visual Studio 打开 `CupDimpleStereo.sln`，平台选择 **x64** 后生成。

运行前需要安装海康 MVS 客户端和相机驱动，并确认相机能在 MVS 中正常预览。`restore-libs.ps1` 会从本机 MVS 安装目录复制 `MvCameraControl.Net.dll`，并从 nuget.org 下载 OpenCvSharp 4.13.0.20260627。

## 文档

- **[新手图文说明](新手图文说明.md)**：完全新手向，带界面截图、编号标注、最短操作流程和常见错误。
- **[详细使用说明](使用说明.md)**：环境、编译部署、界面逐项说明、操作流程、文件格式、命令行、精度验收、故障排查、程序结构。
- [第三方组件与许可](THIRD_PARTY_NOTICES.md)。

## 运行环境

| 项目 | 要求 |
|---|---|
| 系统 | Windows 10/11 x64 |
| 运行时 | .NET Framework 4.8 |
| 相机 | 海康机器人 GigE / USB3 工业相机；建议左右同型号、同镜头 |
| 相机 SDK | 海康 MVS（已验证 4.8.1） |
| 机器人 | 钱江控制器，TCP 外部通讯端口（默认 9090） |
| 标定板 | 棋盘格，需知道内角点列/行和实测方格边长 |
| 架构 | 仅 x64 |

## 目录

```text
├─ AppConfig.cs                 # config.xml
├─ Program.cs                   # 入口；--selftest / --audit
├─ MainForm.cs                  # 设备、相机标定、日志
├─ Workspace.cs                 # 手眼标定界面
├─ Camera/CameraManager.cs      # MVS 封装
├─ Imaging/FrameConverter.cs
├─ Robot/QjRobotClient.cs       # 钱江只读位姿
├─ Calibration/
│  ├─ StereoCalibrator.cs
│  ├─ HandEyeCalibrator.cs
│  └─ HandEyePrecision.cs
├─ libs/                        # 第三方 DLL（本仓库默认不含二进制）
├─ docs/images/                 # 新手图文说明的截图
├─ 使用说明.md
├─ 新手图文说明.md
├─ LICENSE
├─ restore-libs.ps1
└─ build.cmd
```

运行时数据（`config.xml`、`calib.yml`、`mono.yml`、`handeye.yml`、`handeye_poses.yml`、`CalibImages/`、`HandEyeImages/`）位于**可执行文件所在目录**，Debug 和 Release 的数据相互独立。程序不写日志文件；日志只在界面内。

## 自检

```powershell
.\bin\x64\Release\CupDimpleStereo.exe --selftest | Out-Host
```

自检不连接相机或机器人，只验证手眼数学、联合精化和多初值选择，不能证明实机精度。

只读复算示例：

```powershell
.\bin\x64\Release\CupDimpleStereo.exe --audit `
  ".\bin\x64\Debug\handeye_poses.yml" `
  ".\bin\x64\Debug\mono.yml" `
  eye_in_hand 0
```

## 数据与安全

- 标定/YAML 文件通常包含现场相机序列号、工具偏移、机器人 IP 和工件布局；这些文件不提交到仓库，如需分享请先脱敏。
- 海康 MVS SDK 的 `MvCameraControl.Net.dll` 属于厂商商业 SDK，本仓库不包含，请自行安装 MVS 并遵守其许可。
- 程序对机器人只发送状态查询、关闭自动上送和 `@C2&` 读取指令，不发送运动/写参数指令；仍须遵守现场安全规程。

## 反馈与贡献

- 使用问题、缺陷复现和功能建议请提交 GitHub Issues。
- 欢迎提交 Pull Request；请保持现有代码风格，并在提交前运行 `--selftest`。
- 请勿在 Issue、PR 或截图中上传客户工件、现场布局、真实序列号、标定数据或访问令牌。

## 许可

本项目采用 **MIT License** 开源，详见 [LICENSE](LICENSE)。允许自由使用、修改、分发，但需保留版权声明和许可声明。第三方组件遵循各自许可，详见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。