#pragma once

class UWorld;
class AActor;
class UCanvas;

namespace GaitStands
{
bool OtherBody(AActor* Body);
void Tick(UWorld* World,float Dt);
void Draw(UWorld* World,UCanvas* Canvas);
void Forget(UWorld* World);
}
