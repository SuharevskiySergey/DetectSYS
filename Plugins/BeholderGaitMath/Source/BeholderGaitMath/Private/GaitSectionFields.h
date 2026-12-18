#pragma once

#include "GaitBindings.h"
#include "Components/PrimitiveComponent.h"

namespace GaitBindings
{
// Synchronous, per-limb cache. Never held over a tick or a Blueprint recompile.
struct FSectionFields
{
    UClass* Type=nullptr;
    FStructProperty *Rot=nullptr,*Start=nullptr,*End=nullptr;
    FDoubleProperty *Size=nullptr,*Limit=nullptr,*Width=nullptr;
    FBoolProperty *On=nullptr,*Initialized=nullptr;
    FObjectPropertyBase *Cylinder=nullptr,*Contact=nullptr;

    bool Resolve(AActor* Part)
    {
        if (!IsValid(Part)) return false;
        if (Type==Part->GetClass()) return true;
        Type=nullptr;
        Rot=Field<FStructProperty>(Part,"LastRotation");
        Start=Field<FStructProperty>(Part,"StartPoint");
        End=Field<FStructProperty>(Part,"EndPoint");
        Size=Field<FDoubleProperty>(Part,"CurrentLength");
        Limit=Field<FDoubleProperty>(Part,"RuntimeMaxLength");
        Width=Field<FDoubleProperty>(Part,"RuntimeDiameter");
        On=Field<FBoolProperty>(Part,"bContactSensorEnabled");
        Initialized=Field<FBoolProperty>(Part,"bInitialized");
        Cylinder=Field<FObjectPropertyBase>(Part,"Cylinder");
        Contact=Field<FObjectPropertyBase>(Part,"ContactCylinder");
        if (!Rot || Rot->Struct!=TBaseStructure<FRotator>::Get() || !Start || !End ||
            Start->Struct!=TBaseStructure<FVector>::Get() || End->Struct!=Start->Struct ||
            !Size || !Limit || !Width || !On || !Initialized || !Cylinder || !Contact) return false;
        Type=Part->GetClass();
        return true;
    }

    USceneComponent* Mesh(AActor* Part) const
    {
        auto* C=Cylinder->GetObjectPropertyValue_InContainer(Part);
        return IsValid(C) ? Cast<USceneComponent>(C) : nullptr;
    }
    UPrimitiveComponent* Sensor(AActor* Part) const
    {
        auto* C=Contact->GetObjectPropertyValue_InContainer(Part);
        return IsValid(C) ? Cast<UPrimitiveComponent>(C) : nullptr;
    }
};
}
