# 超凡先锋 5.5 运行时碰撞数据读取器

开源署名：LightSnow\
Telegram：[@XiaoxuePD](https://t.me/XiaoxuePD)

这个 C++ 库读取超凡先锋当前场景里的刚体和 PhysX 碰撞形状。它沿着 Messiah 引擎的场景对象往下找，先找到当前加载的关卡和区域，再找每个实体上的刚体和 Shape。游戏从文件加载的碰撞资源、运行时创建的形状都可以出现在这份数据里。

当前适配 Android ARM64 的超凡先锋 **5.5（versionCode 103）**。读取前会核对 `libGame.so` 的 GNU Build ID `19490341f8c4dea7c46bfda21cd23946f81ce9d8`。游戏更新后，需要重新确认结构布局。

## 能读到什么

| 数据 | 内容 |
| --- | --- |
| 刚体 | 所属关卡、区域和实体，运动类型、碰撞组、触发器标志、代数、形状 GUID、姿态、偏移和缩放 |
| 球体、胶囊、盒体 | 类型、局部姿态和尺寸。球体给半径，胶囊给半径与半高，盒体给 XYZ 半轴长 |
| 三角网格等复杂形状 | 能跟到描述符时给出类型、资源地址和局部姿态。三角网格的顶点和索引、凸包和高度场数据还需要单独解码 |

上游诊断曾在 4399 渠道的一个当前场景读到 **341 个刚体和 335 个 Shape 引用**。335 个引用包含 5 个球体、106 个盒体和 224 个三角网格。同一份资源可以被多个刚体引用，数量会随场景加载变化。

## 怎么接入

库依赖 C++17 标准库。可以用 CMake 的 `add_subdirectory` 加入现有项目，再链接 `cfxf::collision_reader`。接口在 [include/cfxf/collision_reader.h](include/cfxf/collision_reader.h)。

从你有权调试的进程或同一份内存快照提供两个回调。

1. **读内存**。实现 `MemoryReader::Read`。给定源地址和长度，把完整字节复制到 `destination`，成功才返回 `true`。
2. **取当前场景**。实现 `Source::ResolveScene`。填入 `libGame.so` 加载基址和当前原生 `IWorld` 地址。进程或场景切换时，让 `Scene::generation` 改变。读取离线快照时，这三个值可以在同一次采样中记录好。

在调试侧可以从当前 `Space.world` 找到原生 `IWorld`。5.5 的 Python 包装对象 `+0x20` 指向 holder，holder 的 `+0x08` 回指包装对象，`+0x18` 指向原生对象。关卡加载完成、`Space.world` 与 `world_loader.world` 指向同一个世界时再交给读取器。库会核对原生 `IWorld` 类型，并在返回数据前再向调用方取一次当前场景。

```cpp
#include <cfxf/collision_reader.h>
#include <cstdio>

void inspect(cfxf::collision::MemoryReader memory,
             cfxf::collision::Source::ResolveScene currentScene, void* sceneContext) {
    using namespace cfxf::collision;
    Snapshot snapshot;
    const auto result = Capture({memory, currentScene, sceneContext}, snapshot);
    if (!result) {
        std::fprintf(stderr, "%s: %s\n", Name(result.status), result.detail);
        return;
    }

    std::printf("刚体数: %zu\n", snapshot.bodies.size());
    for (const auto& body : snapshot.bodies) {
        for (const auto& shape : body.shapes) {
            const char* type = shape.type ? Name(*shape.type) : "unknown";
            std::printf("%s / %s: %s (%s)\n", body.levelName.c_str(),
                        body.entityName.c_str(), type, Name(shape.status));
        }
    }
}
```

`Capture` 返回 `Ready` 表示刚体清单通过校验。每个 Shape 都有自己的状态。比如三角网格可能已经读到了类型和局部姿态，但仍会显示 `Unsupported / GeometryDecode`。如果场景、归属或刚体代数在采集过程中改变，整次采集返回 `Changed`，结果为空。

`bodyPose`、`bodyOffset` 和 `entityTransform` 保留 Messiah 原始 4×3 布局，最后三个数是平移。Shape 的局部姿态使用 `xyzw` 四元数和 `xyz` 平移。每个刚体有自己的采样时间，时间从这一轮采集开始计。

## 编译和跑测试

```sh
cmake -S . -B build
cmake --build build --config Release
cd build
ctest -C Release --output-on-failure
```

测试用的是内置的合成场景。打开 [tests/reader_tests.cpp](tests/reader_tests.cpp) 可以看到两个回调怎样接到读取器上。

公开仓库包含读取源码、文档和合成测试。核心读取流程在 [src/collision_reader.cpp](src/collision_reader.cpp)，本版本偏移集中在 [src/offsets.cpp](src/offsets.cpp)。源码采用 [MIT 许可证](LICENSE)。
