#include "cfxf/collision_reader.h"
#include "offsets.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <new>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace cfxf::collision {
namespace {

using Clock = std::chrono::steady_clock;
constexpr Address kAddressMask = 0x00FFFFFFFFFFFFFFULL;
constexpr Address kMinimumAddress = 0x1000;
constexpr std::size_t kMaxVectorEntries = 64;
constexpr std::size_t kMaxNameBytes = 256;
constexpr std::uint64_t kMaxRegistryEntries = 200'000;
constexpr unsigned kBodySampleAttempts = 3;
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);

Address Untag(Address value) noexcept {
    return value & kAddressMask;
}

bool ValidPointer(Address address) noexcept {
    return address >= kMinimumAddress && address <= kAddressMask &&
           address % sizeof(Address) == 0;
}

bool ReadBytes(MemoryReader reader, Address base, std::size_t offset,
               void* destination, std::size_t size) noexcept {
    if (base < kMinimumAddress || base > kAddressMask || size == 0 ||
        offset > kAddressMask - base) return false;
    const Address address = base + offset;
    return size - 1 <= kAddressMask - address &&
           reader.read(address, destination, size, reader.context);
}

template <typename T>
bool Read(MemoryReader reader, Address base, std::size_t offset, T& value) noexcept {
    static_assert(std::is_trivially_copyable_v<T>);
    return ReadBytes(reader, base, offset, &value, sizeof(value));
}

struct HashHeader {
    Address buckets;
    std::uint64_t bucketCount;
    Address first;
    std::uint64_t size;
};

struct NativeVector {
    Address begin, end, capacity;
};

static_assert(sizeof(HashHeader) == 32 && sizeof(NativeVector) == 24);

bool ValidHeader(const HashHeader& header) noexcept {
    if (header.bucketCount > 4 * kMaxRegistryEntries) return false;
    if (header.size == 0) return Untag(header.first) == 0;
    return header.size <= kMaxRegistryEntries && header.bucketCount != 0 &&
           ValidPointer(Untag(header.buckets)) && ValidPointer(Untag(header.first));
}

bool ValidVector(const NativeVector& vector) noexcept {
    const Address begin = Untag(vector.begin);
    const Address end = Untag(vector.end);
    const Address capacity = Untag(vector.capacity);
    if (begin == 0) return end == 0 && capacity == 0;
    return ValidPointer(begin) && ValidPointer(end) && ValidPointer(capacity) &&
           begin <= end && end <= capacity && capacity - begin <= kMaxVectorEntries * sizeof(Address);
}

std::size_t Count(const NativeVector& vector) noexcept {
    return static_cast<std::size_t>((Untag(vector.end) - Untag(vector.begin)) / sizeof(Address));
}

struct Guard {
    Address address = 0;
    std::array<std::uint8_t, 64> bytes{};
    std::size_t size = 0;
};

enum class GuardStatus { Same, Changed, Unavailable };

GuardStatus CheckGuard(MemoryReader reader, const Guard& guard) noexcept {
    std::array<std::uint8_t, 64> actual{};
    if (!ReadBytes(reader, guard.address, 0, actual.data(), guard.size))
        return GuardStatus::Unavailable;
    return std::memcmp(actual.data(), guard.bytes.data(), guard.size) == 0
        ? GuardStatus::Same : GuardStatus::Changed;
}

template <typename T>
Guard SaveGuard(Address address, const T& value) noexcept {
    static_assert(std::is_trivially_copyable_v<T> && sizeof(T) <= 64);
    Guard guard{};
    guard.address = address;
    guard.size = sizeof(T);
    std::memcpy(guard.bytes.data(), &value, guard.size);
    return guard;
}

struct BlockView {
    const std::uint8_t* bytes;
    std::size_t size, start;

    template <typename T>
    bool Get(std::size_t offset, T& output) const noexcept {
        static_assert(std::is_trivially_copyable_v<T>);
        if (offset < start || offset - start > size || sizeof(T) > size - (offset - start)) return false;
        std::memcpy(&output, bytes + (offset - start), sizeof(T));
        return true;
    }
};

struct BodyIdentity {
    Address vtable = 0, owner = 0, actor = 0;
    NativeVector resources{};
    std::array<std::uint8_t, 16> guid{};
    std::uint32_t generation = 0, group = 0;
    std::uint16_t motion = 0;
    std::uint8_t trigger = 0;

    bool SameAs(const BodyIdentity& other) const noexcept {
        return vtable == other.vtable && owner == other.owner && actor == other.actor &&
               resources.begin == other.resources.begin && resources.end == other.resources.end &&
               resources.capacity == other.resources.capacity && guid == other.guid &&
               generation == other.generation && group == other.group && motion == other.motion &&
               trigger == other.trigger;
    }
};

struct BodyState {
    BodyIdentity identity;
    std::array<std::int32_t, 3> centre{};
    Matrix4x3 entityTransform{}, offset{}, pose{};
    std::array<float, 3> scale{};

    bool SameAs(const BodyState& other) const noexcept {
        return identity.SameAs(other.identity) && centre == other.centre &&
               entityTransform == other.entityTransform && offset == other.offset &&
               pose == other.pose && scale == other.scale;
    }
};

template <std::size_t N>
bool Finite(const std::array<float, N>& values) noexcept {
    return std::all_of(values.begin(), values.end(), [](float value) { return std::isfinite(value); });
}

class Reader {
public:
    Reader(const Source& source, const CaptureOptions& options)
        : source_(source), options_(options), layout_(offsets::V55()) {}

    CaptureResult Run(Snapshot& output) {
        if (!Tick()) return result_;
        if (!source_.resolveScene(source_.sceneContext, snapshot_.scene))
            return Fail(CaptureStatus::Unavailable, "scene unavailable");
        if (!ValidPointer(ImageBase()) || !ValidPointer(World()))
            return Fail(CaptureStatus::InvalidArgument, "invalid image base or IWorld address");
        if (!CheckBuild(false) || !ObjectType(World(), layout_.worldVtable)) return result_;

        if (!Observe(World(), layout_.worldDefaultLevel, defaultLevel_)) return result_;
        defaultLevel_ = Untag(defaultLevel_);
        if (!ValidPointer(defaultLevel_))
            return Fail(CaptureStatus::Unavailable, "default level unavailable", defaultLevel_);

        if (!WalkRegistry(World() + layout_.worldLevels, layout_.nameMapValue,
                          [&](Address level) { return ReadLevel(level); }) ||
            !ReadLevel(defaultLevel_) || !CheckScene() || !Revalidate() ||
            !CheckBuild(true) || !CheckScene() || !Tick()) return result_;

        snapshot_.captureMilliseconds = Elapsed();
        output = std::move(snapshot_);
        return result_;
    }

private:
    struct NameCheck { Address address; std::string value; };
    struct BodyCheck { Address address; BodyIdentity identity; };
    struct ShapeGuard { Guard guard; ShapeStage stage; };
    struct ShapeCheck { std::size_t body, shape; std::vector<ShapeGuard> guards; };

    MemoryReader Memory() const noexcept { return source_.memory; }
    Address ImageBase() const noexcept { return snapshot_.scene.imageBase; }
    Address World() const noexcept { return snapshot_.scene.world; }
    std::uint64_t Elapsed() const noexcept {
        return static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - start_).count());
    }

    CaptureResult Fail(CaptureStatus status, const char* detail, Address address = 0) noexcept {
        result_ = {status, detail, address};
        return result_;
    }

    bool Stop(CaptureStatus status, const char* detail, Address address = 0) noexcept {
        Fail(status, detail, address);
        return false;
    }

    bool Tick() noexcept {
        if (options_.cancelled && options_.cancelled(options_.cancelContext))
            return Stop(CaptureStatus::Cancelled, "capture cancelled");
        if (Elapsed() >= options_.maxMilliseconds)
            return Stop(CaptureStatus::LimitExceeded, "capture time limit exceeded");
        return true;
    }

    bool CheckBuild(bool rechecking) noexcept {
        std::array<std::uint8_t, 20> buildId{};
        if (!Read(Memory(), ImageBase(), layout_.buildId, buildId))
            return Stop(CaptureStatus::Unavailable, "libGame.so build ID unavailable", ImageBase());
        if (buildId != layout_.expectedBuildId)
            return Stop(rechecking ? CaptureStatus::Changed : CaptureStatus::UnsupportedBuild,
                        "libGame.so build ID mismatch", ImageBase());
        return true;
    }

    bool CheckScene() noexcept {
        if (!Tick()) return false;
        Scene current{};
        if (!source_.resolveScene(source_.sceneContext, current))
            return Stop(CaptureStatus::Unavailable, "scene unavailable during recheck");
        const Scene& before = snapshot_.scene;
        if (current.imageBase != before.imageBase || current.world != before.world ||
            current.generation != before.generation)
            return Stop(CaptureStatus::Changed, "scene changed");
        return true;
    }

    template <typename T>
    bool Observe(Address base, std::size_t offset, T& value) {
        if (!Tick()) return false;
        if (!Read(Memory(), base, offset, value))
            return Stop(CaptureStatus::Unavailable, "registry field unavailable", base);
        guards_.push_back(SaveGuard(base + offset, value));
        return true;
    }

    Address VtableRva(Address tagged) const noexcept {
        const Address address = Untag(tagged);
        return address < ImageBase() ? 0 : address - ImageBase();
    }

    bool ObjectType(Address object, Address expected) {
        Address table = 0;
        if (!Observe(object, 0, table)) return false;
        return VtableRva(table) == expected ||
               Stop(CaptureStatus::Unavailable, "unexpected world or level type", object);
    }

    bool ReadName(Address address, std::string& output) {
        std::array<char, kMaxNameBytes> bytes{};
        for (std::size_t i = 0; i < bytes.size(); ++i) {
            if (!Tick()) return false;
            if (!Read(Memory(), address, i, bytes[i]))
                return Stop(CaptureStatus::Unavailable, "object name unavailable", address);
            if (bytes[i] == '\0') {
                output.assign(bytes.data(), i);
                return true;
            }
        }
        return Stop(CaptureStatus::Unavailable, "object name exceeds length limit", address);
    }

    bool ObjectName(Address object, std::string& output) {
        Address pointer = 0;
        if (!Observe(object, layout_.namePointer, pointer)) return false;
        const Address address = Untag(pointer);
        if (!ReadName(address, output)) return false;
        nameChecks_.push_back({address, output});
        return true;
    }

    template <typename Visitor>
    bool WalkRegistry(Address address, std::size_t valueOffset, Visitor visit) {
        HashHeader header{};
        if (!Observe(address, 0, header)) return false;
        if (!ValidHeader(header))
            return Stop(CaptureStatus::Changed, "invalid registry header", address);
        if (header.size > options_.maxRegistryMembers - registryMembers_)
            return Stop(CaptureStatus::LimitExceeded, "registry member limit exceeded", address);
        registryMembers_ += static_cast<std::size_t>(header.size);

        std::unordered_set<Address> seen;
        Address node = Untag(header.first);
        for (std::uint64_t i = 0; i < header.size; ++i) {
            if (!Tick()) return false;
            if (!ValidPointer(node) || !seen.insert(node).second)
                return Stop(CaptureStatus::Changed, "invalid registry link", node);
            Guard guard{};
            guard.address = node;
            guard.size = valueOffset + sizeof(Address);
            if (guard.size > guard.bytes.size() ||
                !ReadBytes(Memory(), node, 0, guard.bytes.data(), guard.size))
                return Stop(CaptureStatus::Unavailable, "registry link unavailable", node);
            Address next = 0, object = 0;
            std::memcpy(&next, guard.bytes.data(), sizeof(next));
            std::memcpy(&object, guard.bytes.data() + valueOffset, sizeof(object));
            guards_.push_back(guard);
            object = Untag(object);
            if (!ValidPointer(object))
                return Stop(CaptureStatus::Changed, "invalid registry member", object);
            if (!visit(object)) return false;
            node = Untag(next);
        }
        return node == 0 || Stop(CaptureStatus::Changed, "registry length changed", address);
    }

    bool ReadLevel(Address level) {
        if (!levels_.insert(level).second) return true;
        if (!ObjectType(level, layout_.levelVtable)) return false;
        std::string name;
        Address root = 0;
        if (!ObjectName(level, name) || !Observe(level, layout_.levelRootArea, root)) return false;
        ++snapshot_.levels;
        if (Untag(root) != 0 && !ReadArea(Untag(root), level, name)) return false;
        return WalkRegistry(level + layout_.levelSubAreas, layout_.nameMapValue,
                            [&](Address area) { return ReadArea(area, level, name); });
    }

    bool ReadArea(Address area, Address level, const std::string& levelName) {
        if (!ValidPointer(area)) return Stop(CaptureStatus::Changed, "invalid area address", area);
        const auto [position, inserted] = areas_.emplace(area, level);
        if (!inserted)
            return position->second == level ||
                   Stop(CaptureStatus::Changed, "area belongs to multiple levels", area);
        Address ownerWorld = 0;
        if (!Observe(area, layout_.areaWorld, ownerWorld)) return false;
        if (Untag(ownerWorld) != World())
            return Stop(CaptureStatus::Changed, "area world changed", area);
        ++snapshot_.areas;
        return WalkRegistry(area + layout_.areaEntities, layout_.entitySetValue,
                            [&](Address entity) { return ReadEntity(entity, area, level, levelName); });
    }

    bool ReadEntity(Address entity, Address area, Address level, const std::string& levelName) {
        Address table = 0, ownerArea = 0;
        NativeVector bodies{};
        if (!Observe(entity, 0, table)) return false;
        const Address rva = VtableRva(table);
        if (std::find(layout_.entityVtables.begin(), layout_.entityVtables.end(), rva) ==
            layout_.entityVtables.end())
            return Stop(CaptureStatus::Unavailable, "unsupported IEntity type", entity);
        if (!Observe(entity, layout_.entityArea, ownerArea) ||
            !Observe(entity, layout_.entityBodies, bodies)) return false;
        if (Untag(ownerArea) != area || !ValidVector(bodies))
            return Stop(CaptureStatus::Changed, "entity ownership or body vector changed", entity);
        ++snapshot_.entities;
        const auto size = Count(bodies);
        if (size == 0) return true;

        std::string entityName;
        if (!ObjectName(entity, entityName)) return false;
        for (std::size_t i = 0; i < size; ++i) {
            Address address = 0;
            if (!Observe(Untag(bodies.begin), i * sizeof(Address), address)) return false;
            RigidBody body{};
            body.level = level;
            body.area = area;
            body.entity = entity;
            body.component = Untag(address);
            body.indexInEntity = i;
            body.defaultLevel = level == defaultLevel_;
            body.levelName = levelName;
            body.entityName = entityName;
            if (!ReadBody(body)) return false;
        }
        return true;
    }

    bool ReadBodyFields(Address address, BodyIdentity& identity, BodyState* state = nullptr) const noexcept {
        std::array<std::uint8_t, 128> head{};
        std::array<std::uint8_t, 1024> fields{};
        const auto start = layout_.bodyGroup;
        const auto end = layout_.bodyGeneration + sizeof(identity.generation);
        const auto headSize = layout_.bodyOwner + sizeof(identity.owner);
        if (headSize > head.size() || end < start || end - start > fields.size() ||
            !ReadBytes(Memory(), address, 0, head.data(), headSize) ||
            !ReadBytes(Memory(), address, start, fields.data(), end - start)) return false;

        const BlockView prefix{head.data(), headSize, 0};
        const BlockView data{fields.data(), end - start, start};
        if (!prefix.Get(0, identity.vtable) || !prefix.Get(layout_.bodyOwner, identity.owner) ||
            !data.Get(layout_.bodyGroup, identity.group) ||
            !data.Get(layout_.bodyTrigger, identity.trigger) ||
            !data.Get(layout_.bodyResources, identity.resources) ||
            !data.Get(layout_.bodyMotion, identity.motion) ||
            !data.Get(layout_.bodyShapeGuid, identity.guid) ||
            !data.Get(layout_.bodyActor, identity.actor) ||
            !data.Get(layout_.bodyGeneration, identity.generation)) return false;

        return !state || (data.Get(layout_.bodyOffset, state->offset) &&
                          data.Get(layout_.bodyScale, state->scale) &&
                          data.Get(layout_.bodyPose, state->pose));
    }

    bool ReadBodyState(const RigidBody& body, BodyState& state) {
        if (!ReadBodyFields(body.component, state.identity, &state))
            return Stop(CaptureStatus::Unavailable, "rigid body unavailable", body.component);
        if (VtableRva(state.identity.vtable) != layout_.bodyVtable)
            return Stop(CaptureStatus::Unavailable, "unsupported rigid body type", body.component);
        if (Untag(state.identity.owner) != body.entity || !ValidVector(state.identity.resources))
            return Stop(CaptureStatus::Changed, "rigid body owner or shape vector changed", body.component);

        std::array<std::uint8_t, 512> entity{};
        const auto start = layout_.entityTransform;
        const auto end = layout_.entityCentre + sizeof(state.centre);
        if (end < start || end - start > entity.size() ||
            !ReadBytes(Memory(), body.entity, start, entity.data(), end - start))
            return Stop(CaptureStatus::Unavailable, "entity transform unavailable", body.entity);
        const BlockView data{entity.data(), end - start, start};
        if (!data.Get(layout_.entityTransform, state.entityTransform) ||
            !data.Get(layout_.entityCentre, state.centre))
            return Stop(CaptureStatus::Unavailable, "entity transform unavailable", body.entity);
        if (!Finite(state.entityTransform) || !Finite(state.offset) ||
            !Finite(state.pose) || !Finite(state.scale))
            return Stop(CaptureStatus::Unavailable, "invalid rigid body transform", body.component);
        return true;
    }

    bool ReadBody(RigidBody& body) {
        if (snapshot_.bodies.size() >= options_.maxBodies)
            return Stop(CaptureStatus::LimitExceeded, "rigid body limit exceeded", body.component);
        if (!ValidPointer(body.component))
            return Stop(CaptureStatus::Changed, "invalid rigid body address", body.component);

        BodyState state{};
        bool stable = false;
        for (unsigned attempt = 0; attempt < kBodySampleAttempts; ++attempt) {
            BodyState after{};
            if (!Tick() || !ReadBodyState(body, state) || !ReadBodyState(body, after)) return false;
            if (state.SameAs(after)) {
                stable = true;
                break;
            }
        }
        if (!stable)
            return Stop(CaptureStatus::Changed, "rigid body changed during sampling", body.component);

        const auto& identity = state.identity;
        body.actor = Untag(identity.actor);
        body.generation = identity.generation;
        body.group = identity.group;
        body.motion = identity.motion;
        body.trigger = identity.trigger;
        body.shapeGuid = identity.guid;
        body.centre = state.centre;
        body.entityTransform = state.entityTransform;
        body.bodyOffset = state.offset;
        body.bodyPose = state.pose;
        body.scale = state.scale;
        body.sampledAtMilliseconds = Elapsed();

        const auto size = Count(identity.resources);
        if (size > options_.maxShapeRefs - shapeRefs_)
            return Stop(CaptureStatus::LimitExceeded, "shape reference limit exceeded", body.component);
        shapeRefs_ += size;
        body.shapes.reserve(size);
        for (std::size_t i = 0; i < size; ++i) {
            Address resource = 0;
            if (!Observe(Untag(identity.resources.begin), i * sizeof(Address), resource)) return false;
            ShapeCheck check{snapshot_.bodies.size(), i, {}};
            body.shapes.push_back(ReadShape(Untag(resource), check.guards));
            if (!result_) return false;
            shapeChecks_.push_back(std::move(check));
        }
        bodyChecks_.push_back({body.component, identity});
        snapshot_.bodies.push_back(std::move(body));
        return true;
    }

    Shape ReadShape(Address resource, std::vector<ShapeGuard>& guards) {
        Shape shape{};
        shape.resource = resource;
        if (!ValidPointer(resource)) {
            shape.status = ShapeStatus::Invalid;
            return shape;
        }
        const auto read = [&](Address object, std::size_t offset, auto& value, ShapeStage stage) {
            shape.stage = stage;
            if (!Tick() || !Read(Memory(), object, offset, value)) return false;
            guards.push_back({SaveGuard(object + offset, value), stage});
            return true;
        };
        const auto typed = [&](Address object, Address expected, ShapeStage stage) {
            Address table = 0;
            if (!read(object, 0, table, stage)) return false;
            if (VtableRva(table) == expected) return true;
            shape.status = ShapeStatus::Unsupported;
            return false;
        };
        const auto next = [&](Address object, std::size_t offset, Address& pointer, ShapeStage stage) {
            if (!read(object, offset, pointer, stage)) return false;
            pointer = Untag(pointer);
            if (ValidPointer(pointer)) return true;
            shape.status = ShapeStatus::Invalid;
            return false;
        };

        Address table = 0, readyOwner = 0;
        if (!read(resource, 0, table, ShapeStage::ResourceType)) return shape;
        shape.resourceVtableRva = VtableRva(table);
        if (std::find(layout_.resourceVtables.begin(), layout_.resourceVtables.end(),
                      shape.resourceVtableRva) == layout_.resourceVtables.end()) {
            shape.status = ShapeStatus::Unsupported;
            return shape;
        }
        if (!read(resource, layout_.resourceReadyOwner, readyOwner, ShapeStage::ReadyOwner) ||
            readyOwner == 0 ||
            !next(resource, layout_.resourceImpl, shape.impl, ShapeStage::Impl) ||
            !typed(shape.impl, layout_.implVtable, ShapeStage::ImplType) ||
            !next(shape.impl, layout_.implHolder, shape.holder, ShapeStage::Holder) ||
            !typed(shape.holder, layout_.holderVtable, ShapeStage::HolderType) ||
            !next(shape.holder, layout_.holderNative, shape.native, ShapeStage::Native) ||
            !typed(shape.native, layout_.nativeVtable, ShapeStage::NativeType) ||
            !next(shape.native, layout_.nativeGeometry, shape.geometry, ShapeStage::Geometry)) return shape;

        std::uint32_t type = 0;
        if (!read(shape.geometry, 0, type, ShapeStage::GeometryType)) return shape;
        if (type > static_cast<std::uint32_t>(GeometryType::Heightfield)) {
            shape.status = ShapeStatus::Invalid;
            return shape;
        }
        shape.type = static_cast<GeometryType>(type);

        std::array<float, 7> rawPose{};
        if (!read(shape.native, layout_.nativePose, rawPose, ShapeStage::LocalPose)) return shape;
        const float normSquared = rawPose[0] * rawPose[0] + rawPose[1] * rawPose[1] +
                                  rawPose[2] * rawPose[2] + rawPose[3] * rawPose[3];
        if (!Finite(rawPose) || !std::isfinite(normSquared) ||
            std::fabs(normSquared - 1.0F) > 0.003F ||
            std::any_of(rawPose.begin() + 4, rawPose.end(),
                        [](float value) { return std::fabs(value) > 1.0e7F; })) {
            shape.status = ShapeStatus::Invalid;
            return shape;
        }
        shape.localPose = ShapePose{
            {rawPose[0], rawPose[1], rawPose[2], rawPose[3]},
            {rawPose[4], rawPose[5], rawPose[6]}
        };

        Primitive primitive{};
        switch (*shape.type) {
            case GeometryType::Sphere: primitive.dimensionCount = 1; break;
            case GeometryType::Capsule: primitive.dimensionCount = 2; break;
            case GeometryType::Box: primitive.dimensionCount = 3; break;
            default:
                shape.status = ShapeStatus::Unsupported;
                shape.stage = ShapeStage::GeometryDecode;
                return shape;
        }
        for (std::size_t i = 0; i < primitive.dimensionCount; ++i) {
            float value = 0;
            if (!read(shape.geometry, sizeof(type) + i * sizeof(value),
                      value, ShapeStage::PrimitiveDimensions)) return shape;
            const bool zeroAllowed = shape.type == GeometryType::Capsule && i == 1;
            if (!std::isfinite(value) || value < 0 || (!zeroAllowed && value == 0) || value > 1.0e6F) {
                shape.status = ShapeStatus::Invalid;
                return shape;
            }
            primitive.dimensions[i] = value;
        }
        shape.primitive = primitive;
        shape.status = ShapeStatus::Ready;
        shape.stage = ShapeStage::Complete;
        return shape;
    }

    bool Revalidate() {
        for (const auto& check : bodyChecks_) {
            if (!Tick()) return false;
            BodyIdentity current{};
            if (!ReadBodyFields(check.address, current))
                return Stop(CaptureStatus::Unavailable, "rigid body recheck unavailable", check.address);
            if (!check.identity.SameAs(current))
                return Stop(CaptureStatus::Changed, "rigid body identity changed", check.address);
        }
        for (const auto& check : nameChecks_) {
            std::string current;
            if (!ReadName(check.address, current)) return false;
            if (current != check.value)
                return Stop(CaptureStatus::Changed, "object name changed", check.address);
        }
        for (const auto& check : shapeChecks_) {
            auto& shape = snapshot_.bodies[check.body].shapes[check.shape];
            for (const auto& field : check.guards) {
                if (!Tick()) return false;
                const auto checkStatus = CheckGuard(Memory(), field.guard);
                if (checkStatus == GuardStatus::Same) continue;
                shape.status = checkStatus == GuardStatus::Changed
                    ? ShapeStatus::Changed : ShapeStatus::Unavailable;
                shape.stage = field.stage;
                shape.type.reset();
                shape.localPose.reset();
                shape.primitive.reset();
                break;
            }
        }
        for (const auto& guard : guards_) {
            if (!Tick()) return false;
            const auto checkStatus = CheckGuard(Memory(), guard);
            if (checkStatus == GuardStatus::Unavailable)
                return Stop(CaptureStatus::Unavailable, "registry recheck unavailable", guard.address);
            if (checkStatus == GuardStatus::Changed)
                return Stop(CaptureStatus::Changed, "registry changed", guard.address);
        }
        return true;
    }

    const Source& source_;
    const CaptureOptions& options_;
    const offsets::Layout& layout_;
    const Clock::time_point start_ = Clock::now();
    CaptureResult result_{CaptureStatus::Ready, "", 0};
    Snapshot snapshot_;
    Address defaultLevel_ = 0;
    std::size_t registryMembers_ = 0, shapeRefs_ = 0;
    std::unordered_set<Address> levels_;
    std::unordered_map<Address, Address> areas_;
    std::vector<Guard> guards_;
    std::vector<NameCheck> nameChecks_;
    std::vector<BodyCheck> bodyChecks_;
    std::vector<ShapeCheck> shapeChecks_;
};

}

CaptureResult Capture(const Source& source, Snapshot& output, const CaptureOptions& options) {
    output = {};
    if (!source.memory.read || !source.resolveScene)
        return {CaptureStatus::InvalidArgument, "missing memory or scene callback", 0};
    const std::uint16_t littleEndian = 1;
    if (*reinterpret_cast<const unsigned char*>(&littleEndian) != 1)
        return {CaptureStatus::UnsupportedBuild, "reader host must be little endian", 0};
    try {
        return Reader(source, options).Run(output);
    } catch (const std::bad_alloc&) {
        return {CaptureStatus::AllocationFailure, "snapshot allocation failed", 0};
    }
}

const char* Name(CaptureStatus status) noexcept {
    switch (status) {
        case CaptureStatus::Ready: return "ready";
        case CaptureStatus::InvalidArgument: return "invalid-argument";
        case CaptureStatus::UnsupportedBuild: return "unsupported-build";
        case CaptureStatus::Unavailable: return "unavailable";
        case CaptureStatus::Changed: return "changed";
        case CaptureStatus::LimitExceeded: return "limit-exceeded";
        case CaptureStatus::Cancelled: return "cancelled";
        case CaptureStatus::AllocationFailure: return "allocation-failure";
    }
    return "unknown";
}

const char* Name(ShapeStatus status) noexcept {
    switch (status) {
        case ShapeStatus::Ready: return "ready";
        case ShapeStatus::Unavailable: return "unavailable";
        case ShapeStatus::Changed: return "changed";
        case ShapeStatus::Unsupported: return "unsupported";
        case ShapeStatus::Invalid: return "invalid";
    }
    return "unknown";
}

const char* Name(ShapeStage stage) noexcept {
    switch (stage) {
        case ShapeStage::Resource: return "resource";
        case ShapeStage::ResourceType: return "resource-type";
        case ShapeStage::ReadyOwner: return "ready-owner";
        case ShapeStage::Impl: return "impl";
        case ShapeStage::ImplType: return "impl-type";
        case ShapeStage::Holder: return "holder";
        case ShapeStage::HolderType: return "holder-type";
        case ShapeStage::Native: return "native";
        case ShapeStage::NativeType: return "native-type";
        case ShapeStage::Geometry: return "geometry";
        case ShapeStage::GeometryType: return "geometry-type";
        case ShapeStage::LocalPose: return "local-pose";
        case ShapeStage::GeometryDecode: return "geometry-decode";
        case ShapeStage::PrimitiveDimensions: return "primitive-dimensions";
        case ShapeStage::Complete: return "complete";
    }
    return "unknown";
}

const char* Name(GeometryType type) noexcept {
    switch (type) {
        case GeometryType::Sphere: return "sphere";
        case GeometryType::Plane: return "plane";
        case GeometryType::Capsule: return "capsule";
        case GeometryType::Box: return "box";
        case GeometryType::Convex: return "convex";
        case GeometryType::TriangleMesh: return "triangle-mesh";
        case GeometryType::Heightfield: return "heightfield";
    }
    return "unknown";
}

}
