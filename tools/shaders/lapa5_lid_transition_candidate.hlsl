// UNINSTALLED / UNCOMPILED source-only candidate. NOT a full replacement.
// Inputs: LocalPosition(float3, sphere-centered REST), UV(float2),
// FrameNormal(float3), FrameTangent(float3), PlaneDistance(float),
// InnerRadius(float), OuterRadius(float), GeometryMode(float EXACT 0/1/2).
// Modes: 0 regular plane; 1 EXPLICIT tapered-policy opt-in; 2 commanded CLOSED.
// Return DeltaLocal(float3). Additional outputs NormalLocal(float3),
// GeometryValid(float1). Host must admit WHOLE pose before any assignment.
// Invalid zero-WPO return is REST WITH APERTURE, not a closed-safe fallback.
// Mode2 does not read a plane; frame must be explicitly supplied by the host.
const float Pi = 3.141592653589793;
const float RestAperture = 0.05;
NormalLocal = float3(0, 0, 1);
GeometryValid = 0.0;
if (!all(isfinite(LocalPosition)) || !all(isfinite(UV))
    || !all(isfinite(FrameNormal)) || !all(isfinite(FrameTangent))
    || !isfinite(InnerRadius) || !isfinite(OuterRadius)
    || !isfinite(GeometryMode)
    || (GeometryMode != 0.0 && GeometryMode != 1.0 && GeometryMode != 2.0)
    || InnerRadius <= 0.0 || OuterRadius <= InnerRadius)
    return float3(0, 0, 0);
float nLength = length(FrameNormal), uLength = length(FrameTangent);
if (!isfinite(nLength) || !isfinite(uLength)
    || abs(nLength - 1.0) > 0.0001 || abs(uLength - 1.0) > 0.0001
    || abs(dot(FrameNormal, FrameTangent)) > 0.0001)
    return float3(0, 0, 0);
// No independent gameplay orientation: this frame comes from the admitted
// contact plane, or from an explicitly selected CLOSED frame at the endpoint.
float3 n = FrameNormal;
float3 u = FrameTangent;
float3 v = cross(n, u);
float radius = length(LocalPosition);
if (!isfinite(radius) || radius < 0.0001)
    return float3(0, 0, 0);
float surface = floor(UV.x / 2.0 + 0.00001);
if (surface < 0.0 || surface > 2.0)
    return float3(0, 0, 0);
// Supports the existing TWO-row rim only, not arbitrary intermediate radii.
float nearInner = abs(radius / InnerRadius - 1.0);
float nearOuter = abs(radius / OuterRadius - 1.0);
if ((surface < 0.5 && nearOuter > 0.00001)
    || (surface >= 0.5 && surface < 1.5 && nearInner > 0.00001)
    || (surface > 1.5 && min(nearInner, nearOuter) > 0.00001))
    return float3(0, 0, 0);
float phi = atan2(LocalPosition.y, LocalPosition.x);
float3 e = cos(phi)*u + sin(phi)*v;
float restTheta = acos(clamp(LocalPosition.z / radius, -1.0, 1.0));
float t = saturate((restTheta - RestAperture) / (Pi - RestAperture));
if (surface > 1.5) t = 0.0;
float aperture = 0.0;
float3 wallNormal = -n;
if (GeometryMode != 2.0)
{
    if (!isfinite(PlaneDistance) || PlaneDistance < 0.0 || PlaneDistance >= OuterRadius)
        return float3(0, 0, 0);
    if ((GeometryMode == 0.0 && PlaneDistance >= InnerRadius)
        || (GeometryMode == 1.0 && PlaneDistance < InnerRadius))
        return float3(0, 0, 0);
    float hi = GeometryMode == 0.0 ? PlaneDistance : InnerRadius;
    float ratioOuter = PlaneDistance / OuterRadius;
    float ratioInner = hi / InnerRadius;
    float rhoOuter = OuterRadius * sqrt(max(0.0, (1.0-ratioOuter)*(1.0+ratioOuter)));
    float rhoInner = InnerRadius * sqrt(max(0.0, (1.0-ratioInner)*(1.0+ratioInner)));
    float dh = PlaneDistance - hi;
    float dr = rhoOuter - rhoInner;
    // Scaled normalization avoids squaring large section lengths.
    float scale = max(abs(dh), abs(dr));
    if (!isfinite(scale) || scale <= 0.0)
        return float3(0, 0, 0);
    wallNormal = normalize((dh/scale)*e - (dr/scale)*n);
    // Deliberate inner full-sphere geometry ONLY in explicit tapered mode.
    // Input d is not repaired; regular mode above still refuses d>=inner.
    bool isInner = surface < 1.5 ? surface >= 0.5 : nearInner < nearOuter;
    float nominalRadius = isInner ? InnerRadius : OuterRadius;
    float height = isInner ? hi : PlaneDistance;
    aperture = acos(clamp(height / nominalRadius, -1.0, 1.0));
}
else if (restTheta <= RestAperture + 0.000001)
{
    t = 0.0;
}
float theta = lerp(aperture, Pi, t);
float3 radial = sin(theta)*e + cos(theta)*n;
if (theta == 0.0) radial = n;
if (t >= 1.0) radial = -n;
float3 target = radius * radial;
// At cone apex/closed rim, this finite wall normal is ONLY a placeholder:
// the wall is degenerate there. GeometryValid does NOT certify a regular normal.
NormalLocal = surface < 0.5 ? radial : (surface < 1.5 ? -radial : wallNormal);
if (!all(isfinite(target)) || !all(isfinite(NormalLocal)))
    return float3(0, 0, 0);
GeometryValid = 1.0; // Arithmetic admission only, NOT topology/contact acceptance.
return target - LocalPosition;
