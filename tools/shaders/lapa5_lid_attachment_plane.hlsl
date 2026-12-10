// UNINSTALLED / UNCOMPILED draft. Explicit editor permission required to install.
// Inputs: LocalPosition(float3), UV(float2), PlaneNormal(float3),
// PlaneDistance(float), CommandedClosed(float: EXACTLY 0 or 1).
// Output DeltaLocal(float3); additional NormalLocal(float3).
// Plane equation dot(normalized PlaneNormal, P) = PlaneDistance in EYELID LOCAL.
// Host must subtract the calibrated sphere center before this node and apply
// corresponding translation outside it; this draft assumes center == local0.
// Plane comes FROM calibrated attachment points, not independent Opening knobs.
const float Pi = 3.141592653589793;
const float RestAperture = 0.05;
NormalLocal = float3(0, 0, 1);
if (!all(isfinite(LocalPosition)) || !all(isfinite(UV))
    || !isfinite(CommandedClosed)
    || (CommandedClosed != 0.0 && CommandedClosed != 1.0))
    return float3(0, 0, 0); // REST fallback, NOT a closed-safe pose.

float radius = length(LocalPosition);
if (!isfinite(radius) || radius < 0.0001)
    return float3(0, 0, 0);

float surface = floor(UV.x / 2.0 + 0.00001);
if (surface < 0.0 || surface > 2.0)
    return float3(0, 0, 0);
float phi = atan2(LocalPosition.y, LocalPosition.x);
float restTheta = acos(clamp(LocalPosition.z / radius, -1.0, 1.0));
float t = saturate((restTheta - RestAperture) / (Pi - RestAperture));
if (surface > 1.5) t = 0.0;

// Explicit endpoint only, NOT an invalid-plane fallback or blend weight.
// Fixed local +Z pole is a candidate convention, not a claw pose solver.
// No plane inputs are read in this branch. Host must still admit mesh/frame.
if (CommandedClosed == 1.0)
{
    // Snap the original boundary row to one EXACT pole despite roundoff.
    // All longitudes meet; rim triangles collapse to a radial line 26..27.
    float closedT = restTheta <= RestAperture + 0.000001 ? 0.0 : t;
    float closedTheta = Pi * closedT;
    float3 closedRadial = float3(sin(closedTheta) * cos(phi),
                                sin(closedTheta) * sin(phi), cos(closedTheta));
    if (closedT <= 0.0) closedRadial = float3(0, 0, 1);
    if (closedT >= 1.0) closedRadial = float3(0, 0, -1);
    NormalLocal = surface < 0.5 ? closedRadial
        : (surface < 1.5 ? -closedRadial : float3(0, 0, -1));
    // Rim normal above is only a finite placeholder for zero-area faces.
    return radius * closedRadial - LocalPosition;
}

if (!all(isfinite(PlaneNormal)) || !isfinite(PlaneDistance))
    return float3(0, 0, 0);
float normalLength = length(PlaneNormal);
if (!isfinite(normalLength) || normalLength < 0.0001)
    return float3(0, 0, 0);
float3 n = PlaneNormal / normalLength;
// Shortest-arc +Z -> n transport. Reject the antipodal singular region;
// host must choose a continuous oriented normal and constrain its allowed cone.
if (n.z <= -0.9999 || abs(PlaneDistance) >= radius)
    return float3(0, 0, 0);

// Inner and outer radii use DIFFERENT polar angles for the SAME plane.
// Thus both aperture boundaries lie on that plane, unlike equal-angle shells.
float aperture = acos(clamp(PlaneDistance / radius, -1.0, 1.0));
float theta = lerp(aperture, Pi, t);
float st = sin(theta), ct = cos(theta);
float3 radial = float3(st * cos(phi), st * sin(phi), ct);
float3 v = float3(-n.y, n.x, 0);
float3 rotatedRadial = radial + cross(v, radial)
    + cross(v, cross(v, radial)) / (1.0 + n.z);
float3 target = radius * rotatedRadial;
if (surface < 0.5)
    NormalLocal = rotatedRadial;
else if (surface < 1.5)
    NormalLocal = -rotatedRadial;
else
    NormalLocal = -n; // Aperture-facing normal of planar annular thickness wall.
return target - LocalPosition;
