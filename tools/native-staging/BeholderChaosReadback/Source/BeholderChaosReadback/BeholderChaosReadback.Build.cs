using UnrealBuildTool;

public class BeholderChaosReadback : ModuleRules
{
    public BeholderChaosReadback(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        PublicDependencyModuleNames.Add("Core");
        PrivateDependencyModuleNames.AddRange(new[] { "CoreUObject", "Engine", "PhysicsCore", "Chaos", "Json", "PythonScriptPlugin" });
    }
}
