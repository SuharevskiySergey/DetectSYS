#include "BeholderGaitMathLibrary.h"
#include "GaitBindings.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/World.h"

namespace
{
using namespace GaitBindings;

// BP arrays may contain object wrappers, packed bools and byte-backed enums.
// Write through their reflected properties, never by reinterpreting array storage.
struct FSectionArray
{
    FArrayProperty* Property;
    UObject* Owner;

    FSectionArray(UObject* InOwner, FName Name)
        : Property(Field<FArrayProperty>(InOwner, Name)), Owner(InOwner) {}

    template<class T> T* Inner() const
    {
        return Property ? CastField<T>(Property->Inner) : nullptr;
    }

    template<class T> bool Holds() const
    {
        const auto* P = Inner<FStructProperty>();
        return P && P->Struct == TBaseStructure<T>::Get();
    }

    void* Slot(int32 Index) const
    {
        FScriptArrayHelper Array(Property, Property->ContainerPtrToValuePtr<void>(Owner));
        if (!Index) Array.Resize(40);
        return Array.GetRawPtr(Index);
    }
};
}

bool UBeholderGaitMathLibrary::CaptureGaitSections(AActor* Driver)
{
    if (!IsInGameThread() || !Flag(Driver, "ClockOwned") || Flag(Driver, "ShiftSaved") ||
        !Driver->GetWorld() || !Driver->GetWorld()->IsGameWorld()) return false;
    auto* Leg = ObjectField<AActor>(Driver, "Leg7ZLeg");
    if (!Flag(Leg, "bReady") || !Flag(Leg, "bAllSectionsValid")) return false;

    FSectionArray Sections(Driver,"ShiftSections"), Meshes(Driver,"ShiftCylinders"), Sensors(Driver,"ShiftSensors");
    FSectionArray Geometry(Driver,"ShiftGeometry"), SensorGeometry(Driver,"ShiftSensorGeometry");
    FSectionArray Rotation(Driver,"ShiftRotations"), Length(Driver,"ShiftLengths");
    FSectionArray Starts(Driver,"ShiftStarts"), Ends(Driver,"ShiftEnds");
    FSectionArray Shown(Driver,"ShiftShown"), Enabled(Driver,"ShiftSensorEnabled"), Collision(Driver,"ShiftSensorCollision");
    auto* SectionRef = Sections.Inner<FObjectPropertyBase>();
    auto* MeshRef = Meshes.Inner<FObjectPropertyBase>();
    auto* SensorRef = Sensors.Inner<FObjectPropertyBase>();
    auto* LengthValue = Length.Inner<FDoubleProperty>();
    auto* Visible = Shown.Inner<FBoolProperty>();
    auto* Active = Enabled.Inner<FBoolProperty>();
    auto* Mode = Collision.Inner<FByteProperty>();
    if (!SectionRef || !MeshRef || !SensorRef || !LengthValue || !Visible || !Active ||
        !Mode || Mode->Enum != StaticEnum<ECollisionEnabled::Type>() ||
        !Geometry.Holds<FTransform>() || !SensorGeometry.Holds<FTransform>() ||
        !Rotation.Holds<FRotator>() || !Starts.Holds<FVector>() || !Ends.Holds<FVector>()) return false;

    // The caller clears ShiftSaved before capture and publishes it only on success.
    AActor* Seen[40];
    for (int32 I=0; I<40; ++I)
    {
        auto* Part = ActorAt(Leg,"Sections",40,I);
        if (!Flag(Part,"bInitialized") || !Part->IsA(SectionRef->PropertyClass)) return false;
        for (int32 J=0; J<I; ++J) if (Seen[J]==Part) return false;
        Seen[I] = Part;
        auto* Mesh = ObjectField<USceneComponent>(Part,"Cylinder");
        auto* Sensor = ObjectField<UPrimitiveComponent>(Part,"ContactCylinder");
        auto* Rot = Field<FStructProperty>(Part,"LastRotation");
        auto* Start = Field<FStructProperty>(Part,"StartPoint");
        auto* End = Field<FStructProperty>(Part,"EndPoint");
        auto* Size = Field<FDoubleProperty>(Part,"CurrentLength");
        auto* On = Field<FBoolProperty>(Part,"bContactSensorEnabled");
        if (!Mesh || !Sensor || !Mesh->IsA(MeshRef->PropertyClass) || !Sensor->IsA(SensorRef->PropertyClass) ||
            !Rot || Rot->Struct!=TBaseStructure<FRotator>::Get() || !Start || !End ||
            Start->Struct!=TBaseStructure<FVector>::Get() || End->Struct!=Start->Struct || !Size || !On) return false;

        SectionRef->SetObjectPropertyValue(Sections.Slot(I),Part);
        MeshRef->SetObjectPropertyValue(Meshes.Slot(I),Mesh);
        SensorRef->SetObjectPropertyValue(Sensors.Slot(I),Sensor);
        *static_cast<FTransform*>(Geometry.Slot(I)) = Mesh->GetRelativeTransform();
        *static_cast<FTransform*>(SensorGeometry.Slot(I)) = Sensor->GetRelativeTransform();
        *static_cast<FRotator*>(Rotation.Slot(I)) = *Rot->ContainerPtrToValuePtr<FRotator>(Part);
        *static_cast<FVector*>(Starts.Slot(I)) = *Start->ContainerPtrToValuePtr<FVector>(Part);
        *static_cast<FVector*>(Ends.Slot(I)) = *End->ContainerPtrToValuePtr<FVector>(Part);
        LengthValue->SetPropertyValue(Length.Slot(I),Size->GetPropertyValue_InContainer(Part));
        Visible->SetPropertyValue(Shown.Slot(I),Mesh->IsVisible());
        Active->SetPropertyValue(Enabled.Slot(I),On->GetPropertyValue_InContainer(Part));
        Mode->SetPropertyValue(Collision.Slot(I),static_cast<uint8>(Sensor->GetCollisionEnabled()));
    }
    return true;
}
