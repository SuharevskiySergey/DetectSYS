#pragma once
#include "CoreMinimal.h"

namespace GaitMeter
{
enum EWork { Plan, World, Pose, Skin, Surface, Choice, Forecast, Handoff, Count };
inline double Times[Count]{};
struct FSample
{
    EWork Work;
    double Start;
    explicit FSample(EWork In) : Work(In), Start(FPlatformTime::Seconds()) {}
    ~FSample() { Times[Work] += (FPlatformTime::Seconds()-Start)*1000; }
};
}
