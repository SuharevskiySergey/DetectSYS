using UnrealBuildTool;

public class BeholderGaitMath : ModuleRules
{
    public BeholderGaitMath(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine" });
        PrivateDependencyModuleNames.Add("ProceduralMeshComponent");
        PrivateDependencyModuleNames.Add("InputCore");
        PrivateDependencyModuleNames.AddRange(new[] { "Chaos", "ChaosCore", "PhysicsCore" });
    }
}
