#pragma once

class UWorld;
class AActor;
class AHUD;
class UCanvas;

namespace GaitStands
{
bool OtherBody(AActor* Body);
void Tick(UWorld* World,float Dt);
void Draw(AHUD* Hud,UCanvas* Canvas);
void Forget(UWorld* World);
}
