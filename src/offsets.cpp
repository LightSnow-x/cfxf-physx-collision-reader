#include "offsets.h"

namespace cfxf::collision::offsets {

const Layout& V55() noexcept {
    static constexpr Layout layout = [] {
        Layout value{};
        value.buildId = 0x12E0;
        value.expectedBuildId = {0x19, 0x49, 0x03, 0x41, 0xF8, 0xC4, 0xDE, 0xA7, 0xC4, 0x6B,
                                 0xFD, 0xA2, 0x1C, 0xD2, 0x39, 0x46, 0xF8, 0x1C, 0xE9, 0xD8};

        value.worldVtable = 0x6B368A0;
        value.levelVtable = 0x6B35CE8;
        value.bodyVtable = 0x715CF08;
        value.entityVtables = {0x6B35988, 0x6B358B0, 0x6B36F20, 0x6BFC1E8, 0x6BFD030};
        value.namePointer = 0x10;
        value.worldLevels = 0xE0;
        value.worldDefaultLevel = 0x110;
        value.levelRootArea = 0xE0;
        value.levelSubAreas = 0xE8;
        value.areaWorld = 0x98;
        value.areaEntities = 0xB0;
        value.nameMapValue = 0x28;
        value.entitySetValue = 0x10;
        value.entityArea = 0x88;
        value.entityBodies = 0xE8;
        value.entityTransform = 0x58;
        value.entityCentre = 0x180;

        value.bodyOwner = 0x40;
        value.bodyGroup = 0x17C;
        value.bodyOffset = 0x180;
        value.bodyTrigger = 0x32C;
        value.bodyResources = 0x330;
        value.bodyMotion = 0x360;
        value.bodyScale = 0x36C;
        value.bodyShapeGuid = 0x3C8;
        value.bodyActor = 0x3D8;
        value.bodyPose = 0x400;
        value.bodyGeneration = 0x46C;

        value.resourceVtables = {0x6E7FCF8, 0x6E7FB50};
        value.implVtable = 0x716EF28;
        value.holderVtable = 0x711AB98;
        value.nativeVtable = 0x711A758;
        value.resourceReadyOwner = 0x8;
        value.resourceImpl = 0x10;
        value.implHolder = 0x18;
        value.holderNative = 0x18;
        value.nativeGeometry = 0x40;
        value.nativePose = 0x1C;

        value.triangleMeshVtables = {0x6B9D5D8, 0x6B9D820, 0x6B9D720};
        value.geometryScale = 0x4;
        value.geometryRotation = 0x10;
        value.geometryMesh = 0x28;
        value.meshVertexCount = 0x1C;
        value.meshTriangleCount = 0x20;
        value.meshVertices = 0x28;
        value.meshIndices = 0x30;
        value.meshFlags = 0x5C;
        value.meshSmallIndexFlag = 0x2;
        return value;
    }();
    return layout;
}

}
