#include "cfxf/collision_reader.h"
#include "../src/offsets.h"

#include <array>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

using namespace cfxf::collision;

struct Fixture {
    static constexpr Address image = 0x10000000;
    static constexpr Address world = image + 0x3000;
    static constexpr Address level = image + 0x4000;
    static constexpr Address area = image + 0x5000;
    static constexpr Address subArea = image + 0x5200;
    static constexpr Address entity = image + 0x6000;
    static constexpr Address camera = image + 0x6400;
    static constexpr Address body = image + 0x7000;
    static constexpr Address bodyArray = image + 0x7500;
    static constexpr Address shapeArray = image + 0x7600;
    static constexpr Address boxResource = image + 0x7700;
    static constexpr Address meshResource = image + 0x7900;
    static constexpr Address boxGeometry = image + 0x7C00;
    static constexpr Address meshGeometry = image + 0x7D00;
    static constexpr Address levelNode = image + 0x8A00;
    static constexpr Address areaNode = image + 0x8B00;
    static constexpr Address entityNode = image + 0x8C00;
    static constexpr Address cameraNode = image + 0x8D00;
    static constexpr Address bucket = image + 0x9000;

    const offsets::Layout& layout = offsets::V55();
    std::vector<std::uint8_t> memory = std::vector<std::uint8_t>(0xA000);
    Address failedAddress = 0;
    Address mutateAfterRead = 0;
    Address mutateAddress = 0;
    std::uint32_t mutateValue = 0;
    bool switchScene = false;
    unsigned sceneResolves = 0;

    template <typename T>
    void Put(Address address, const T& value) noexcept {
        std::memcpy(memory.data() + (address - image), &value, sizeof(value));
    }

    void Registry(Address address, Address node, std::size_t valueOffset, Address object) {
        Put(address, std::array<Address, 4>{bucket, 1, node, 1});
        Put(node + valueOffset, object);
    }

    void AddShape(Address resource, Address geometry, bool fileBacked, GeometryType type) {
        const Address impl = resource + 0x40, holder = resource + 0x80, native = resource + 0xC0;
        Put(resource, image + layout.resourceVtables[fileBacked ? 1 : 0]);
        Put(resource + layout.resourceReadyOwner, impl);
        Put(resource + layout.resourceImpl, impl);
        Put(impl, image + layout.implVtable);
        Put(impl + layout.implHolder, holder);
        Put(holder, image + layout.holderVtable);
        Put(holder + layout.holderNative, native);
        Put(native, image + layout.nativeVtable);
        Put(native + layout.nativeGeometry, geometry);
        Put(native + layout.nativePose, std::array<float, 7>{0, 0, 0, 1, 0, 0, 0});
        Put(geometry, type);
    }

    Fixture() {
        Put(image + layout.buildId, layout.expectedBuildId);
        Put(world, image + layout.worldVtable);
        Put(world + layout.worldDefaultLevel, level);
        Registry(world + layout.worldLevels, levelNode, layout.nameMapValue, level);
        Put(level, image + layout.levelVtable);
        Put(level + layout.namePointer, image + 0x9100);
        Put(image + 0x9100, "test-level");
        Put(level + layout.levelRootArea, area);
        Registry(level + layout.levelSubAreas, areaNode, layout.nameMapValue, subArea);
        Put(area + layout.areaWorld, world);
        Put(subArea + layout.areaWorld, world);
        Registry(area + layout.areaEntities, entityNode, layout.entitySetValue, entity);
        Registry(subArea + layout.areaEntities, cameraNode, layout.entitySetValue, camera);

        Put(entity, image + layout.entityVtables[0]);
        Put(entity + layout.namePointer, image + 0x9200);
        Put(image + 0x9200, "test-body");
        Put(entity + layout.entityArea, area);
        Put(entity + layout.entityBodies, std::array<Address, 3>{bodyArray, bodyArray + 8, bodyArray + 8});
        Put(camera, image + layout.entityVtables[3]);
        Put(camera + layout.entityArea, subArea);
        Put(bodyArray, body);

        Put(body, image + layout.bodyVtable);
        Put(body + layout.bodyOwner, entity);
        Put(body + layout.bodyActor, image + 0x9300);
        Put(body + layout.bodyGroup, std::uint32_t{9});
        Put(body + layout.bodyMotion, std::uint16_t{2});
        Put(body + layout.bodyGeneration, std::uint32_t{7});
        Put(body + layout.bodyScale, std::array<float, 3>{1, 1, 1});
        Put(body + layout.bodyResources, std::array<Address, 3>{shapeArray, shapeArray + 16, shapeArray + 16});
        Put(shapeArray, std::array<Address, 2>{boxResource, meshResource});

        const Matrix4x3 transform{1, 0, 0, 0, 1, 0, 0, 0, 1, 3, 4, 5};
        Put(entity + layout.entityTransform, transform);
        Put(body + layout.bodyPose, transform);
        AddShape(boxResource, boxGeometry, false, GeometryType::Box);
        Put(boxGeometry + sizeof(GeometryType), std::array<float, 3>{0.5F, 1.0F, 2.0F});
        AddShape(meshResource, meshGeometry, true, GeometryType::TriangleMesh);
    }

    static bool Read(Address address, void* destination, std::size_t size, void* context) noexcept {
        auto& fixture = *static_cast<Fixture*>(context);
        if (address < image || address - image > fixture.memory.size() ||
            size > fixture.memory.size() - (address - image) ||
            (fixture.failedAddress >= address && fixture.failedAddress - address < size)) return false;
        std::memcpy(destination, fixture.memory.data() + (address - image), size);
        if (address == fixture.mutateAfterRead) {
            fixture.Put(fixture.mutateAddress, fixture.mutateValue);
            fixture.mutateAfterRead = 0;
        }
        return true;
    }

    static bool Resolve(void* context, Scene& scene) noexcept {
        auto& fixture = *static_cast<Fixture*>(context);
        ++fixture.sceneResolves;
        scene = {image, world, fixture.switchScene && fixture.sceneResolves > 1 ? 2U : 1U};
        return true;
    }

    Source Input() noexcept { return {{Read, this}, Resolve, this}; }
};

bool Check(bool condition, const char* message) {
    if (!condition) std::fprintf(stderr, "%s\n", message);
    return condition;
}

bool ReadsOwnedBodiesAndShapes() {
    Fixture input;
    Snapshot output;
    const auto result = Capture(input.Input(), output);
    if (!Check(static_cast<bool>(result), result.detail) ||
        !Check(output.levels == 1 && output.areas == 2 && output.entities == 2 &&
               output.bodies.size() == 1, "registry counts or DefaultLevel dedup")) return false;
    const auto& body = output.bodies.front();
    if (!Check(body.defaultLevel && body.levelName == "test-level" && body.entityName == "test-body" &&
               body.entity == Fixture::entity && body.component == Fixture::body && body.group == 9 &&
               body.motion == 2 && body.generation == 7 && body.bodyPose[9] == 3 &&
               body.shapes.size() == 2, "body ownership or metadata")) return false;
    const auto& box = body.shapes[0];
    const auto& mesh = body.shapes[1];
    if (box.status != ShapeStatus::Ready || mesh.stage != ShapeStage::GeometryDecode)
        std::fprintf(stderr, "box=%s/%s mesh=%s/%s\n",
                     Name(box.status), Name(box.stage), Name(mesh.status), Name(mesh.stage));
    return Check(box.status == ShapeStatus::Ready && box.stage == ShapeStage::Complete &&
                 box.type == GeometryType::Box && box.localPose && box.primitive &&
                 box.primitive->dimensionCount == 3 && box.primitive->dimensions[2] == 2,
                 "box dimensions or pose") &&
           Check(mesh.status == ShapeStatus::Unsupported && mesh.stage == ShapeStage::GeometryDecode &&
                 mesh.type == GeometryType::TriangleMesh && mesh.localPose && !mesh.primitive &&
                 mesh.resourceVtableRva == input.layout.resourceVtables[1],
                 "mesh metadata or file-backed shape resource");
}

bool FailsClosedAndRecovers() {
    Fixture input;
    Snapshot output;
    const auto capture = [&](CaptureStatus expected, const CaptureOptions& options = CaptureOptions{}) {
        const auto result = Capture(input.Input(), output, options);
        if (result.status != expected)
            std::fprintf(stderr, "expected %s, got %s\n", Name(expected), Name(result.status));
        return Check(result.status == expected, result.detail) &&
               Check(expected == CaptureStatus::Ready || output.bodies.empty(), "failed capture published bodies");
    };
    if (!capture(CaptureStatus::Ready)) return false;
    input.Put(Fixture::image + input.layout.buildId, std::uint8_t{0});
    if (!capture(CaptureStatus::UnsupportedBuild)) return false;
    input.Put(Fixture::image + input.layout.buildId, input.layout.expectedBuildId);

    input.failedAddress = Fixture::body + input.layout.bodyGeneration;
    if (!capture(CaptureStatus::Unavailable)) return false;
    input.failedAddress = 0;

    input.mutateAfterRead = Fixture::meshGeometry;
    input.mutateAddress = Fixture::body + input.layout.bodyGeneration;
    input.mutateValue = 8;
    if (!capture(CaptureStatus::Changed) || !capture(CaptureStatus::Ready)) return false;

    input.switchScene = true;
    input.sceneResolves = 0;
    if (!capture(CaptureStatus::Changed)) return false;
    input.switchScene = false;

    CaptureOptions options{};
    options.maxShapeRefs = 1;
    if (!capture(CaptureStatus::LimitExceeded, options)) return false;
    options = {};
    options.cancelled = [](void*) noexcept { return true; };
    return capture(CaptureStatus::Cancelled, options) && capture(CaptureStatus::Ready);
}

bool ClearsChangedShapePayload() {
    Fixture input;
    Snapshot output;
    input.mutateAfterRead = Fixture::meshGeometry;
    input.mutateAddress = Fixture::boxGeometry + sizeof(GeometryType);
    const float halfExtent = 1.0F;
    std::memcpy(&input.mutateValue, &halfExtent, sizeof(halfExtent));
    const auto result = Capture(input.Input(), output);
    if (!Check(static_cast<bool>(result) && output.bodies.size() == 1 &&
               output.bodies[0].shapes.size() == 2, "shape change dropped stable body")) return false;
    const auto& shape = output.bodies[0].shapes[0];
    return Check(shape.status == ShapeStatus::Changed && shape.stage == ShapeStage::PrimitiveDimensions &&
                 !shape.type && !shape.localPose && !shape.primitive,
                 "changed shape retained stale geometry");
}

}

int main() {
    return ReadsOwnedBodiesAndShapes() && FailsClosedAndRecovers() && ClearsChangedShapePayload() ? 0 : 1;
}
