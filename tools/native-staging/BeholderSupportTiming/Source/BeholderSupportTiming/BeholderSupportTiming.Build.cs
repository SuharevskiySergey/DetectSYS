using UnrealBuildTool;

public class BeholderSupportTiming : ModuleRules
{
    public BeholderSupportTiming(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        PrivateDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine", "Chaos" });
    }
}
