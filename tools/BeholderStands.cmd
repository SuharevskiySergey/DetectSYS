@echo off
setlocal
rem Standalone preview. These rendering overrides apply to this process only.
set "EDITOR=%ProgramFiles%\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor.exe"
for %%F in ("%~dp0..\Detectsystemp.uproject") do set "PROJECT=%%~fF"
if not exist "%EDITOR%" (
    echo Unreal Editor 5.9 not found at "%EDITOR%"
    exit /b 1
)
set "PREVIEW=r.DynamicGlobalIlluminationMethod 0,r.ReflectionMethod 0,r.Shadow.Virtual.Enable 0,r.ShadowQuality 2,r.AntiAliasingMethod 1,r.MotionBlurQuality 0,r.VolumetricFog 0,r.VolumetricCloud 0"
rem Optional throughput preset: 720p output, 80 percent internal resolution.
if /I "%~1"=="fast" set "PREVIEW=%PREVIEW%,r.ScreenPercentage 80,r.ShadowQuality 0,r.SSR.Quality 0,r.AmbientOcclusionLevels 0,r.BloomQuality 0,r.DepthOfFieldQuality 0,r.LensFlareQuality 0,r.Fog 0,r.SkyAtmosphere 0,r.ContactShadows 0,r.VSync 0"
start "Beholder" "%EDITOR%" "%PROJECT%" /Game/ThirdPerson/Lvl_ThirdPerson -game -windowed -ResX=1280 -ResY=720 -NoSplash -NoP4 -NoLiveCoding -DisablePlugins=EngineWire,BeholderSupportTiming -ModelContextProtocolPort=8074 -ExecCmds="%PREVIEW%"
