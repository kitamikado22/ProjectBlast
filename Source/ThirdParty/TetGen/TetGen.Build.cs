using UnrealBuildTool;
using System.IO;

public class TetGen : ModuleRules
{
    public TetGen(ReadOnlyTargetRules Target) : base(Target)
    {
        Type = ModuleType.CPlusPlus;
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

        bEnableExceptions = true; // C++の throw / try / catch を許可
        bUseRTTI = true;          // dynamic_cast や typeid を許可

        ShadowVariableWarningLevel = WarningLevel.Off;
        bEnableUndefinedIdentifierWarnings = false;

        PublicDefinitions.Add("TETLIBRARY");
        PublicIncludePaths.Add(ModuleDirectory);
        PublicDependencyModuleNames.AddRange(new string[] { "Core" });
    }
}