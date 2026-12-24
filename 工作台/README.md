# 焊缝视觉精定位工作台

适用于 Windows 10 / 11 的 64 位电脑。

1. [下载 main 完整压缩包](https://github.com/baolongzhanshi67/WeldVision/archive/refs/heads/main.zip)，右键选择“全部提取”。已经用 Git 获取仓库的电脑可直接拉取 main。
2. 打开解压后的“工作台”文件夹，双击 WeldVision.exe。请保留同目录的 DLL、qt.conf 和各个插件子文件夹。需要转移到其他电脑时，复制整个“工作台”文件夹即可。
3. 首次使用可先离线打开自己的回放图片。现场采集另需安装大恒相机驱动及匹配的 Galaxy SDK。新松只读通信的 64 位依赖和原厂通用配置已随附。请保留实验电脑专用的 SiaSunRobot.lic，与 WeldVision.exe 放在同一目录。首次使用如无有效授权，请联系设备方。打开「机器人通信 → 检查本机 SDK」验证，检查成功后再连接控制器。

已有本地同名 DLL 或 XML 时，请先备份。若 Git 提示未跟踪文件会被覆盖，可改用新目录拉取。现场定制的 XML 请由设备方核对后使用。不要用强制清理命令覆盖现场文件。

公开工作台不含现场照片、设备授权或本机标定参数。更新前请先关闭程序，保留原有现场配置和标定文件。请勿将这些文件提交到公开仓库。

## 第三方组件

- 工作台动态链接未修改的 Qt 6.7.3，包括 Core、Gui、Widgets、Network 和 Qt Base 中的 Windows 平台、样式及图像插件。Qt 由 The Qt Company Ltd. 及其他贡献者享有版权，按 [GNU LGPL 第 3 版](第三方许可/LGPL-3.0-only.txt) 提供，另附 [GNU GPL 第 3 版](第三方许可/GPL-3.0-only.txt)。允许替换兼容的 Qt 动态库，并允许为调试对这些库的修改而进行逆向工程。[下载对应 Qt Base 源码及构建脚本](https://download.qt.io/archive/qt/6.7/6.7.3/submodules/qtbase-everywhere-src-6.7.3.tar.xz) · [Qt 第三方声明](第三方许可/Qt-attributions.txt)
- OpenCV 4.5.0 由 OpenCV 项目及其贡献者享有版权。[Apache 2.0 许可](第三方许可/OpenCV-Apache-2.0.txt) · [OpenCV 第三方声明](第三方许可/OpenCV-attributions.txt)
- 新松 RobotSDK.dll、LicenceManager.dll、SysConfig.xml、InstConfig.xml 取自新松 3.6 Windows x64 配套，相关权利归原权利人。此工作台仅使用状态和位姿查询。
- Microsoft Visual C++ 2013 x64 运行库（msvcp120.dll、msvcr120.dll）见 [微软分发说明](https://learn.microsoft.com/en-us/visualstudio/releases/2013/2013-redistribution-vs)。
- Microsoft Visual C++ x64 运行库由 Microsoft Corporation 享有版权，随本应用提供，适用微软许可条款。[微软运行库分发说明](https://learn.microsoft.com/en-us/visualstudio/releases/2026/redistribution)
