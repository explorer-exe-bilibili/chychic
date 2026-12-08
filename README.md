# chychic

## 构建 STM32 固件

使用 CMake 3.22 或更新版本，并确保 Ninja 和 `arm-none-eabi-gcc` 工具链在 PATH 中。
仓库根目录没有 CMake 工程，预设和 `CMakeLists.txt` 都在 `stm32/`：

```sh
cd stm32
cmake --preset Debug
cmake --build --preset Debug
```

固件位于 `stm32/build/Debug/chychic_project.elf`。发布构建换成 `Release` 预设，产物在 `stm32/build/Release/`。

CLion 打开仓库根目录或 `stm32` 目录都可以，但 CMake profile 要指向 `stm32/CMakeLists.txt`。若 profile 仍关联目录迁移前的缓存，使用 **Reset Cache and Reload Project** 重新加载；产物跟随 profile 的构建目录，默认是 `stm32/build/<preset>`。

## 运行上位机

上位机的运行入口是 `host/teleop.py`（网页遥控 + 主循环 + 比赛剧本）。Windows 下双击 `host/start_teleop.bat` 启动它，或手动：

```sh
cd host
python teleop.py --port sim --camera ""     # 无硬件冒烟，只开网页
```

接车时把 `--port` 换成 `ble`（蓝牙模块直连）、`android`（手机当主控）或 `COM3` 这类串口。启动后浏览器打开 `http://<车上设备IP>:8000`（在本机跑就是 `http://127.0.0.1:8000`）。标定、比赛剧本和摄像头参数的详细说明见 [robot/README.md](robot/README.md)。
