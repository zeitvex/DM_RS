# 项目介绍与打包指南

## 1. 项目介绍

本项目是使用达妙硬件驱动灵足电机的项目整合。

首先是上位机，usb转can用的是达妙最基础款，可以用于灵足电机测试各项基本功能，适合和我一样没买灵足官方usb转can但有达妙基础款usb转can的人，通过pyinstall封装的exe文件可以在windows上直接运行。打包好的exe文件在`dist`文件夹下。

另，附赠一份达妙MC02（STM32H723VGT6）驱动灵足电机的工程，在`Lingzu_Control_Project`文件夹下，根据辽科的代码增加了灵足电机的控制，双路驱动8个电机，用的MIT模式。没有过多测试可能会有bug。
![上位机截图1](picture/pic%20(1).png)
![上位机截图2](picture/pic%20(2).png)
### 核心源码
| 文件名 | 说明 |
| :--- | :--- |
| `gui_app.py` | **程序入口**，包含主界面初始化和事件循环。 |
| `gui_backend.py` | 后端逻辑层，协调 GUI 与底层驱动。 |
| `gui_utils.py` | UI 工具函数及参数表定义 (`PARAMETER_TABLE`)。 |
| `robstride_driver.py` | RobStride 电机核心驱动，处理运动控制算法。 |
| `dm_usb_adapter.py` | 串口通信适配器，负责字节流的收发与校验。 |
| `motor.py` | 电机对象模型定义。 |
| `constants.py` | 全局常量配置。 |
### 核心功能
*   **多模式控制**: 支持 MIT 模式（位置、速度、力矩混合控制）、位置模式和速度模式。
*   **实时监控**: 可实时绘制位置、速度、力矩、温度和母线电流波形。
*   **参数配置**: 提供可视化的参数读写界面，支持修改 PID 增益、限制值、零点设置及 CAN ID 修改。
*   **设备管理**: 具备自动扫描总线电机、快速连接和故障清除功能。
*   **轻量高效**: 基于 Python Tkinter 开发，无需安装庞大的运行库，启动速度快。

---

## 2. 虚拟环境打包指南

为了确保打包出的 EXE 文件体积最小且环境纯净，本项目推荐使用专用的虚拟环境 (`build_venv`) 进行打包。

### 2.1 准备工作
请确保项目根目录下存在 `build_venv` 文件夹，并且其中已安装 `pyinstaller` 及项目依赖（如 `pyserial`, `matplotlib`）。

### 2.2 执行打包
在项目根目录下打开命令行（CMD 或 PowerShell），直接执行以下命令：

```powershell
.\build_venv\Scripts\pyinstaller -F -w --clean --name "RobStride上位机" ^
    --paths . ^
    --exclude-module PyQt6 ^
    --exclude-module PyQt5 ^
    --exclude-module PySide6 ^
    --exclude-module PySide2 ^
    --hidden-import gui_backend ^
    --hidden-import gui_utils ^
    --hidden-import motor ^
    --hidden-import robstride_driver ^
    --hidden-import dm_usb_adapter ^
    --hidden-import constants ^
    gui_app.py
```

**(单行命令版本，方便复制):**
```powershell
.\build_venv\Scripts\pyinstaller -F -w --clean --name "RobStride上位机" --paths . --exclude-module PyQt6 --exclude-module PyQt5 --exclude-module PySide6 --exclude-module PySide2 --hidden-import gui_backend --hidden-import gui_utils --hidden-import motor --hidden-import robstride_driver --hidden-import dm_usb_adapter --hidden-import constants gui_app.py
```

### 2.3 命令参数详解
| 参数 | 作用 |
| :--- | :--- |
| `.\build_venv\Scripts\pyinstaller` | **关键**: 指定使用虚拟环境中的打包工具，避免使用系统全局环境。 |
| `-F` (`--onefile`) | 生成单个 `.exe` 文件，便于分发。 |
| `-w` (`--windowed`) | 运行时不显示黑色控制台窗口（GUI 程序必备）。 |
| `--clean` | 打包前清理 PyInstaller 缓存，确保构建纯净。 |
| `--name "RobStride上位机"` | 指定生成的可执行文件名称。 |
| `--paths .` | **重要**: 将当前目录加入模块搜索路径，解决 `ModuleNotFoundError`。 |
| `--exclude-module PyQt*` | 显式排除不需要的 Qt 库（Matplotlib 默认可能会引入），大幅减小体积。 |
| `--hidden-import *` | 强制将项目自定义模块（如 `gui_backend`）打包进去，防止动态导入失败。 |

### 2.4 打包结果
*   执行成功后，可执行文件将位于项目根目录下的 **`dist/`** 文件夹中。
*   生成的exe文件可在的 Windows 电脑上直接运行。

## 声明
    通过对灵足EL05,RS02,RS03,RS06进行测试，基本功能均可正常使用，理论上可以支持其他灵足电机。但是，并未经过严格测试，使用时请谨慎，若用此代码造成电机损坏本人均不负责。
