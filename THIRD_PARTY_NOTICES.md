# 第三方组件与许可说明

本仓库源码使用以下第三方组件。各组件的版权和许可归其各自权利人所有。

## 1. OpenCvSharp

- 项目：https://github.com/shimat/opencvsharp
- NuGet：`OpenCvSharp4`、`OpenCvSharp4.runtime.win`
- 已验证版本：4.13.0.20260627
- 许可：Apache License 2.0

## 2. OpenCV

- 项目：https://opencv.org / https://github.com/opencv/opencv
- 已验证版本：4.13.0
- 许可：Apache License 2.0（部分可选组件可能使用其它许可，以其上游说明为准）

## 3. OpenCV videoio FFmpeg 封装

- 文件：`opencv_videoio_ffmpeg4130_64.dll`
- 来源：OpenCvSharp4.runtime.win 的 `runtimes/win-x64/native/`
- 说明：该二进制由 OpenCV 构建，可能包含遵循 LGPL 等许可的 FFmpeg 组件。分发二进制前请核对 OpenCV/FFmpeg 上游许可和动态链接义务。

## 4. 海康机器人 MVS SDK

- 组件：`MvCameraControl.Net.dll` 及其原生运行库 `MvCameraControl.dll`
- 版权：杭州海康机器人股份有限公司
- 许可：海康机器人商业许可/最终用户许可协议，**不是开源许可**
- 本仓库默认不包含这些二进制文件。使用者需自行安装 MVS 客户端，并遵守海康机器人的许可协议；未经授权不得公开再分发。

## 5. 钱江机器人控制器协议

- 本程序实现的是对钱江控制器 TCP 外部通讯的**只读**查询：先发送 `@A&` 查状态、`@A1&` 关闭自动上送，再发送 `@C2&` 解析 `CartesianCoordinates`，不发送运动指令。
- 协议由设备供应商定义。使用前请向供应商确认协议、端口开放和授权；本仓库不包含控制器厂商的专有代码或文档。

## 6. 本仓库代码

本仓库代码采用 **MIT License** 开源，详见 [LICENSE](LICENSE)。允许自由使用、修改、分发，但需保留版权声明和许可声明。第三方组件仍遵循各自许可，见上文章节。

## 7. 免责声明

本程序按“现状”提供，不附带任何明示或暗示的担保，包括但不限于适销性、特定用途适用性和不侵权担保。标定、机器人操作和工业现场使用存在风险，使用者应自行验证结果并遵守现场安全规范。作者/贡献者不对因使用本程序造成的设备损坏、人身伤害、生产损失或数据损失承担责任。