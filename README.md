# chychic

## 构建 STM32 固件

使用 CMake 3.22 或更新版本，并确保 Ninja 和 `arm-none-eabi-gcc` 工具链在 PATH 中。
在仓库根目录执行以下命令：

```sh
cmake --preset Debug
cmake --build --preset Debug
```

固件位于 `build/firmware/Debug/chychic_project.elf`。发布构建使用 `Release` 预设。

CLion 可以打开仓库根目录或 `stm32` 目录。若已有 CMake profile 仍关联目录迁移前的缓存，使用 CLion 的 **Reset Cache and Reload Project** 重新加载。直接从 `stm32` 使用预设时，产物位于 `stm32/build/<preset>`。
