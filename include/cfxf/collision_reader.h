#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace cfxf::collision {

using Address = std::uint64_t;
using Matrix4x3 = std::array<float, 12>;

struct MemoryReader {
    using Read = bool (*)(Address address, void* destination, std::size_t size,
                         void* context) noexcept;
    Read read = nullptr;
    void* context = nullptr;
};

struct Scene {
    Address imageBase = 0;
    Address world = 0;
    std::uint64_t generation = 0;
};

struct Source {
    using ResolveScene = bool (*)(void* context, Scene& scene) noexcept;
    MemoryReader memory;
    ResolveScene resolveScene = nullptr;
    void* sceneContext = nullptr;
};

struct CaptureOptions {
    std::size_t maxRegistryMembers = 200'000;
    std::size_t maxBodies = 50'000;
    std::size_t maxShapeRefs = 200'000;
    std::uint64_t maxMilliseconds = 15'000;
    bool (*cancelled)(void* context) noexcept = nullptr;
    void* cancelContext = nullptr;
};

enum class CaptureStatus : std::uint8_t {
    Ready, InvalidArgument, UnsupportedBuild, Unavailable, Changed, LimitExceeded,
    Cancelled, AllocationFailure
};

struct CaptureResult {
    CaptureStatus status = CaptureStatus::Unavailable;
    const char* detail = "";
    Address address = 0;
    [[nodiscard]] explicit operator bool() const noexcept {
        return status == CaptureStatus::Ready;
    }
};

enum class GeometryType : std::uint32_t {
    Sphere = 0, Plane = 1, Capsule = 2, Box = 3, Convex = 4,
    TriangleMesh = 5, Heightfield = 6
};

enum class ShapeStatus : std::uint8_t { Ready, Unavailable, Changed, Unsupported, Invalid };
enum class ShapeStage : std::uint8_t {
    Resource, ResourceType, ReadyOwner, Impl, ImplType, Holder, HolderType,
    Native, NativeType, Geometry, GeometryType, LocalPose, GeometryDecode,
    PrimitiveDimensions, Complete
};

struct ShapePose {
    std::array<float, 4> rotationXyzw{};
    std::array<float, 3> translation{};
};

struct Primitive {
    std::array<float, 3> dimensions{};
    std::uint8_t dimensionCount = 0;
};

struct Shape {
    Address resource = 0;
    Address resourceVtableRva = 0;
    Address impl = 0, holder = 0, native = 0, geometry = 0;
    ShapeStatus status = ShapeStatus::Unavailable;
    ShapeStage stage = ShapeStage::Resource;
    std::optional<GeometryType> type;
    std::optional<ShapePose> localPose;
    std::optional<Primitive> primitive;
};

struct RigidBody {
    Address level = 0, area = 0, entity = 0, component = 0, actor = 0;
    std::string levelName, entityName;
    std::size_t indexInEntity = 0;
    bool defaultLevel = false;
    std::uint64_t sampledAtMilliseconds = 0;
    std::uint16_t motion = 0;
    std::uint32_t group = 0, generation = 0;
    std::uint8_t trigger = 0;
    std::array<std::uint8_t, 16> shapeGuid{};
    std::array<std::int32_t, 3> centre{};
    Matrix4x3 entityTransform{}, bodyOffset{}, bodyPose{};
    std::array<float, 3> scale{};
    std::vector<Shape> shapes;
};

struct Snapshot {
    Scene scene;
    std::size_t levels = 0, areas = 0, entities = 0;
    std::uint64_t captureMilliseconds = 0;
    std::vector<RigidBody> bodies;
};

[[nodiscard]] CaptureResult Capture(const Source& source, Snapshot& output,
                                    const CaptureOptions& options = {});

[[nodiscard]] const char* Name(CaptureStatus status) noexcept;
[[nodiscard]] const char* Name(ShapeStatus status) noexcept;
[[nodiscard]] const char* Name(ShapeStage stage) noexcept;
[[nodiscard]] const char* Name(GeometryType type) noexcept;

}
