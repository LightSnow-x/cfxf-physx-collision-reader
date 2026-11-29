#pragma once

#include "cfxf/collision_reader.h"

namespace cfxf::collision::offsets {

struct Layout {
    std::size_t buildId;
    std::array<std::uint8_t, 20> expectedBuildId;

    Address worldVtable, levelVtable, bodyVtable;
    std::array<Address, 5> entityVtables;
    std::size_t namePointer, worldLevels, worldDefaultLevel;
    std::size_t levelRootArea, levelSubAreas, areaWorld, areaEntities;
    std::size_t nameMapValue, entitySetValue;
    std::size_t entityArea, entityBodies, entityTransform, entityCentre;

    std::size_t bodyOwner, bodyGroup, bodyOffset, bodyTrigger, bodyResources;
    std::size_t bodyMotion, bodyScale, bodyShapeGuid, bodyActor, bodyPose, bodyGeneration;

    std::array<Address, 2> resourceVtables;
    Address implVtable, holderVtable, nativeVtable;
    std::size_t resourceReadyOwner, resourceImpl, implHolder, holderNative;
    std::size_t nativeGeometry, nativePose;

    std::array<Address, 3> triangleMeshVtables;
    std::size_t geometryScale, geometryRotation, geometryMesh;
    std::size_t meshVertexCount, meshTriangleCount, meshVertices, meshIndices, meshFlags;
    std::uint8_t meshSmallIndexFlag;
};

[[nodiscard]] const Layout& V55() noexcept;

}
