#include "BeholderGaitMathLibrary.h"
#include "GaitBindings.h"
#include "GaitSectionFields.h"
#include "Engine/World.h"
#include "Kismet/KismetMathLibrary.h"

namespace
{
using namespace GaitBindings;

// BP arrays may contain object wrappers, packed bools and byte-backed enums.
// Write through their reflected properties, never by reinterpreting array storage.
struct FSectionArray
{
    FArrayProperty* Property;
    UObject* Owner;
    // Reflection and array bounds are established on the first access.
    // No Blueprint call or resize of this array occurs inside either loop.
    mutable uint8* Data=nullptr;
    mutable int32 Stride=0;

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
        if (!Index)
        {
            FScriptArrayHelper Array(Property, Property->ContainerPtrToValuePtr<void>(Owner));
            Array.Resize(40);
            Data=Array.GetRawPtr(0);
            Stride=Property->Inner->GetSize();
        }
        return Data+Index*Stride;
    }

    const void* Read(int32 Index) const
    {
        if (!Property) return nullptr;
        if (!Data)
        {
            FScriptArrayHelper Array(Property, Property->ContainerPtrToValuePtr<void>(Owner));
            if (Array.Num()!=40) return nullptr;
            Data=Array.GetRawPtr(0);
            Stride=Property->Inner->GetSize();
        }
        return Data+Index*Stride;
    }
};

}

bool UBeholderGaitMathLibrary::VerifyGaitSections(AActor* Driver, bool Applied)
{
    if (!IsInGameThread() || !Flag(Driver,"ClockOwned") || !Flag(Driver,"ShiftSaved")) return false;
    auto* Leg=ObjectField<AActor>(Driver,"Leg7ZLeg");
    if (!Leg || Leg!=ObjectField<AActor>(Driver,"ShiftLeg")) return false;
    FSectionArray Live(Leg,"Points"), Expected(Driver,Applied ? "NudgePoints" : "ShiftPoints");
    if (!Live.Holds<FVector>() || !Expected.Holds<FVector>()) return false;
    const auto& Points=*Live.Property->ContainerPtrToValuePtr<TArray<FVector>>(Leg);
    if (Points.Num()!=41 || Points!=*Expected.Property->ContainerPtrToValuePtr<TArray<FVector>>(Driver)) return false;

    FSectionArray Meshes(Driver,"ShiftCylinders"), Sensors(Driver,"ShiftSensors"), Enabled(Driver,"ShiftSensorEnabled");
    FSectionArray Geometry(Driver,"ShiftGeometry"), SensorGeometry(Driver,"ShiftSensorGeometry");
    auto* MeshRef=Meshes.Inner<FObjectPropertyBase>();
    auto* SensorRef=Sensors.Inner<FObjectPropertyBase>();
    auto* Active=Enabled.Inner<FBoolProperty>();
    if (!MeshRef || !SensorRef || !Active || !Geometry.Holds<FTransform>() || !SensorGeometry.Holds<FTransform>() ||
        !Meshes.Read(0) || !Sensors.Read(0) || !Enabled.Read(0) || !Geometry.Read(0) || !SensorGeometry.Read(0)) return false;
    FSectionFields Fields;
    const FActorRefs Captured(Driver,"ShiftSections",40),Current(Leg,"Sections",40);
    for (int I=0; I<40; ++I)
    {
        auto* Part=Captured[I];
        if (!Fields.Resolve(Part) || Part!=Current[I]) return false;
        auto* Mesh=Fields.Mesh(Part);
        auto* Sensor=Fields.Sensor(Part);
        if (!Mesh || !Sensor || Mesh!=MeshRef->GetObjectPropertyValue(Meshes.Read(I)) ||
            Sensor!=SensorRef->GetObjectPropertyValue(Sensors.Read(I)) ||
            Fields.On->GetPropertyValue_InContainer(Part)!=Active->GetPropertyValue(Enabled.Read(I))) return false;
        if (Applied)
        {
            if (*Fields.Start->ContainerPtrToValuePtr<FVector>(Part)!=Points[I] ||
                *Fields.End->ContainerPtrToValuePtr<FVector>(Part)!=Points[I+1]) return false;
        }
        else if (!UKismetMathLibrary::NearlyEqual_TransformTransform(Mesh->GetRelativeTransform(),
                     *static_cast<const FTransform*>(Geometry.Read(I)),1.e-6f,1.e-6f,1.e-6f) ||
                 !UKismetMathLibrary::NearlyEqual_TransformTransform(Sensor->GetRelativeTransform(),
                     *static_cast<const FTransform*>(SensorGeometry.Read(I)),1.e-6f,1.e-6f,1.e-6f)) return false;
    }
    return true;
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
    FSectionFields Fields;
    const FActorRefs Current(Leg,"Sections",40);
    for (int32 I=0; I<40; ++I)
    {
        auto* Part = Current[I];
        if (!Fields.Resolve(Part) || !Fields.Initialized->GetPropertyValue_InContainer(Part) ||
            !Part->IsA(SectionRef->PropertyClass)) return false;
        for (int32 J=0; J<I; ++J) if (Seen[J]==Part) return false;
        Seen[I] = Part;
        auto* Mesh = Fields.Mesh(Part);
        auto* Sensor = Fields.Sensor(Part);
        if (!Mesh || !Sensor || !Mesh->IsA(MeshRef->PropertyClass) || !Sensor->IsA(SensorRef->PropertyClass)) return false;

        SectionRef->SetObjectPropertyValue(Sections.Slot(I),Part);
        MeshRef->SetObjectPropertyValue(Meshes.Slot(I),Mesh);
        SensorRef->SetObjectPropertyValue(Sensors.Slot(I),Sensor);
        *static_cast<FTransform*>(Geometry.Slot(I)) = Mesh->GetRelativeTransform();
        *static_cast<FTransform*>(SensorGeometry.Slot(I)) = Sensor->GetRelativeTransform();
        *static_cast<FRotator*>(Rotation.Slot(I)) = *Fields.Rot->ContainerPtrToValuePtr<FRotator>(Part);
        *static_cast<FVector*>(Starts.Slot(I)) = *Fields.Start->ContainerPtrToValuePtr<FVector>(Part);
        *static_cast<FVector*>(Ends.Slot(I)) = *Fields.End->ContainerPtrToValuePtr<FVector>(Part);
        LengthValue->SetPropertyValue(Length.Slot(I),Fields.Size->GetPropertyValue_InContainer(Part));
        Visible->SetPropertyValue(Shown.Slot(I),Mesh->IsVisible());
        Active->SetPropertyValue(Enabled.Slot(I),Fields.On->GetPropertyValue_InContainer(Part));
        Mode->SetPropertyValue(Collision.Slot(I),static_cast<uint8>(Sensor->GetCollisionEnabled()));
    }
    return true;
}
