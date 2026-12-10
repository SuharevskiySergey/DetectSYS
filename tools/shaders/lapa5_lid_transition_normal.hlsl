// PIXEL NORMAL ONLY. Never connect the primary output to WPO.
// Same 8 inputs and NormalLocal/GeometryValid outputs as the vertex shader.
// LocalPosition is interpolated REST position, not a point on a nominal sphere.
// GeometryValid stays 0: this helper does NOT admit geometry or claw contacts.
// Analytic normal approximation; not an exact displaced-triangle normal.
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
float3 n = FrameNormal;
float3 u = FrameTangent;
float3 v = cross(n, u);
float radius = length(LocalPosition);
if (!isfinite(radius) || radius < 0.0001)
    return float3(0, 0, 0);
float surface = floor(UV.x / 2.0 + 0.00001);
if (surface < 0.0 || surface > 2.0)
    return float3(0, 0, 0);
// Deliberately NO abs(radius / nominalRadius - 1) vertex admission here.
// Raster interpolation places interior samples inside spherical chords.
float phi = atan2(LocalPosition.y, LocalPosition.x);
float3 e = cos(phi)*u + sin(phi)*v;
float restTheta = acos(clamp(LocalPosition.z / radius, -1.0, 1.0));
float t = saturate((restTheta - RestAperture) / (Pi - RestAperture));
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
    if (surface > 1.5)
    {
        float ro = PlaneDistance / OuterRadius;
        float ri = hi / InnerRadius;
        float rhoOuter = OuterRadius * sqrt(max(0.0, (1.0-ro)*(1.0+ro)));
        float rhoInner = InnerRadius * sqrt(max(0.0, (1.0-ri)*(1.0+ri)));
        float dh = PlaneDistance - hi;
        float dr = rhoOuter - rhoInner;
        float scale = max(abs(dh), abs(dr));
        if (!isfinite(scale) || scale <= 0.0)
            return float3(0, 0, 0);
        wallNormal = normalize((dh/scale)*e - (dr/scale)*n);
    }
    else
    {
        bool isInner = surface >= 0.5;
        float nominalRadius = isInner ? InnerRadius : OuterRadius;
        float height = isInner ? hi : PlaneDistance;
        aperture = acos(clamp(height / nominalRadius, -1.0, 1.0));
    }
}
else if (restTheta <= RestAperture + 0.000001)
{
    t = 0.0;
}
if (surface > 1.5)
{
    // Closed rim/cone apex can be degenerate: this is only a finite placeholder.
    if (all(isfinite(wallNormal))) NormalLocal = wallNormal;
    return float3(0, 0, 0);
}
float theta = lerp(aperture, Pi, t);
float3 radial = sin(theta)*e + cos(theta)*n;
if (theta == 0.0) radial = n;
if (t >= 1.0) radial = -n;
float3 result = surface < 0.5 ? radial : -radial;
if (all(isfinite(result))) NormalLocal = result;
return float3(0, 0, 0);
