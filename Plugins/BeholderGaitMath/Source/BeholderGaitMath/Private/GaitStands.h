#pragma once

class UWorld;
class AActor;
class AHUD;
class UCanvas;

namespace GaitStands
{
bool OtherBody(AActor* Body);
void Tick(UWorld* World,float Dt,bool StartShow);
void UpdatePlayback(UWorld* World,double Dt);
// На показе J оставить над полом только одну строку управления.
bool Draw(AHUD* Hud,UCanvas* Canvas);
void Forget(UWorld* World);
}
