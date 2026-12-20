#pragma once
#include "GameFramework/Actor.h"
#include "UObject/UnrealType.h"

namespace GaitBindings
{
template<class P>
P* Field(UObject* Object, FName Name)
{
    return IsValid(Object) ? FindFProperty<P>(Object->GetClass(), Name) : nullptr;
}

template<class T>
T* ObjectField(UObject* Object, FName Name)
{
    auto* P = Field<FObjectPropertyBase>(Object, Name);
    auto* Value = P ? P->GetObjectPropertyValue_InContainer(Object) : nullptr;
    return IsValid(Value) ? Cast<T>(Value) : nullptr;
}

// Array descriptor for one synchronous pass. Read the live array and
// object references on each access; never retain this across ticks.
struct FActorRefs
{
    UObject* Owner;
    FArrayProperty* Property;
    FObjectPropertyBase* Inner;
    int32 Count;

    FActorRefs(UObject* Object, FName Name, int32 Expected)
        : Owner(Object), Property(Field<FArrayProperty>(Object, Name)),
          Inner(Property ? CastField<FObjectPropertyBase>(Property->Inner) : nullptr), Count(Expected) {}

    AActor* operator[](int32 Index) const
    {
        if (!Inner || !IsValid(Owner) || Index < 0 || Index >= Count) return nullptr;
        FScriptArrayHelper Array(Property, Property->ContainerPtrToValuePtr<void>(Owner));
        if (Array.Num() != Count) return nullptr;
        auto* Item = Inner->GetObjectPropertyValue(Array.GetRawPtr(Index));
        return IsValid(Item) ? Cast<AActor>(Item) : nullptr;
    }
};

inline AActor* ActorAt(UObject* Object, FName Name, int32 Count, int32 Index)
{
    return FActorRefs(Object, Name, Count)[Index];
}

inline bool Flag(UObject* Object, FName Name)
{
    auto* P = Field<FBoolProperty>(Object, Name);
    return P && P->GetPropertyValue_InContainer(Object);
}

inline int32 IndexOf(UObject* Object, FName Name)
{
    auto* P = Field<FIntProperty>(Object, Name);
    return P ? P->GetPropertyValue_InContainer(Object) : -1;
}

inline double Scalar(UObject* Object, FName Name)
{
    auto* P = Field<FDoubleProperty>(Object, Name);
    return P ? P->GetPropertyValue_InContainer(Object) : -1.;
}

inline bool Invoke(AActor* Target, FName Name)
{
    auto* Fn = IsValid(Target) ? Target->FindFunction(Name) : nullptr;
    if (!Fn || Fn->NumParms != 0) return false;
    Target->ProcessEvent(Fn, nullptr);
    return true;
}
}
