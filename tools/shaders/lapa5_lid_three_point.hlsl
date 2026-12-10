// UNINSTALLED source-only candidate. Not compiled or GPU-validated.
// Custom inputs: LocalPosition(float3), UV(float2), AnchorOpening(float3),
// MaxAperture(float), PhaseRadians(float). Main output: DeltaLocal(float3).
// Additional Float3 output: NormalLocal. Same packed surface UVs as old mesh.
// AnchorOpening is independent EYELID state, never implicit live claw positions.
const float Pi = 3.141592653589793;
const float Tau = 6.283185307179586;
const float RestAperture = 0.05;

// Shader cannot raise the Python model's ValueError. This only avoids emitting
// nonfinite WPO for nonfinite inputs; host must reject bad commands BEFORE use.
// Zero WPO leaves the REST mesh, NOT a certified closed/safe eyelid pose.
NormalLocal = float3(0.0, 0.0, 1.0);
if (!all(isfinite(LocalPosition)) || !all(isfinite(UV))
    || !all(isfinite(AnchorOpening)) || !isfinite(MaxAperture)
    || !isfinite(PhaseRadians))
    return float3(0.0, 0.0, 0.0);

float radius = length(LocalPosition);
if (!isfinite(radius) || radius < 0.0001)
    return float3(0.0, 0.0, 0.0);

float phi = atan2(LocalPosition.y, LocalPosition.x);
float surface = floor(UV.x / 2.0 + 0.00001);
if (surface < 0.0 || surface > 2.0)
    return float3(0.0, 0.0, 0.0);

float restTheta = acos(clamp(LocalPosition.z / radius, -1.0, 1.0));
float t = saturate((restTheta - RestAperture) / (Pi - RestAperture));
if (surface > 1.5) t = 0.0;

// Reduce before subtracting to avoid overflowing opposing finite phases.
// Extreme finite phases still lose float precision: no phase accuracy claim.
float wrappedPhi = phi - Tau * floor(phi / Tau);
float wrappedPhase = fmod(PhaseRadians, Tau);
if (wrappedPhase < 0.0) wrappedPhase += Tau;
float relative = wrappedPhi - wrappedPhase;
if (relative < 0.0) relative += Tau;
if (relative >= Tau) relative -= Tau;
float width = Tau / 3.0;
int segment = min(2, (int)floor(relative / width));
float u = saturate((relative - (float)segment * width) / width);
float3 anchors = saturate(AnchorOpening);
float a = segment == 0 ? anchors.x : (segment == 1 ? anchors.y : anchors.z);
float b = segment == 0 ? anchors.y : (segment == 1 ? anchors.z : anchors.x);
float maximum = clamp(MaxAperture, 0.01, 1.4);
float weight = u * u * (3.0 - 2.0 * u);
float aperture = maximum * (a + (b - a) * weight);
float derivative = maximum * (b - a) * 6.0 * u * (1.0 - u) / width;

float theta = lerp(aperture, Pi, t);
float st = sin(theta), ct = cos(theta);
float sp = sin(phi), cp = cos(phi);
float3 radial = float3(st * cp, st * sp, ct);
float3 newPosition = radius * radial;
if (surface < 0.5)
    NormalLocal = radial;
else if (surface < 1.5)
    NormalLocal = -radial;
else
{
    // For A(phi), normal to the wall is A'*e_phi - sin(A)*e_theta,
    // not the old symmetric -e_theta. Rim t=0 so theta==aperture.
    float scale = max(abs(st), abs(derivative));
    if (scale == 0.0)
        NormalLocal = float3(-ct * cp, -ct * sp, st); // Collapsed-rim display fallback.
    else
    {
        float rw = -st / scale;
        float aw = derivative / scale;
        float inverseNorm = rsqrt(rw * rw + aw * aw);
        NormalLocal = float3(rw * ct * cp - aw * sp,
                             rw * ct * sp + aw * cp,
                             -rw * st) * inverseNorm;
    }
}
return newPosition - LocalPosition;
