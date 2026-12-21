// UV0: cornea in a unit disk; each moving blade uses 2..3 across the
// overlapping edge, 0..1 outwards. All colour values are linear.
IrisLight = float3(0, 0, 0);
if (EyeUV.x > 1.5)
{
    float s = EyeUV.x - 2.0, t = EyeUV.y;
    float fold = smoothstep(0.0, 0.10, s) * smoothstep(0.0, 0.24, 1.0-s);
    float fibre = sin(96*s + 3*sin(t*8)) * sin(37*s - 7*t);
    float3 skin = float3(0.62, 0.45, 0.28);
    float3 muscle = lerp(float3(0.14, 0.025, 0.033), skin, smoothstep(0.0, 0.95, t));
    muscle *= (0.45 + 0.55*fold) * (1.0 + 0.07*fibre);
    muscle += float3(0.12, 0.055, 0.035)*exp(-1700*(t-0.045)*(t-0.045));
    GlossRoughness = lerp(0.32, 0.68, t);
    return lerp(muscle, skin, smoothstep(0.63, 0.93, t));
}

float2 p = EyeUV;
float r = length(p);
float a = atan2(p.y, p.x + 0.00001);
float edge = max(fwidth(r), 0.002);
float fibres = 0.5 + 0.22*sin(71*a + 3*sin(a*17+r*8)) +
               0.18*sin(113*a - 5*r) + 0.10*sin(a*37+r*35);
float3 iris = lerp(float3(0.006, 0.052, 0.048), float3(0.08, 0.67, 0.42), fibres);
iris = lerp(iris, float3(0.98, 0.44, 0.045)*(0.4+fibres), 1-smoothstep(0.21, 0.43, r));
iris *= 1.0 - 0.88*smoothstep(0.49, 0.625, r);
float veins = pow(saturate(0.5+0.5*sin(23*a + 3*sin(8*a+9*r))), 18);
float3 white = lerp(float3(0.89, 0.70, 0.53), float3(0.30, 0.046, 0.04),
                    saturate(smoothstep(0.74, 1.04, r) + 0.25*veins));
float3 colour = lerp(iris, white, smoothstep(0.64-edge, 0.662+edge, r));
float pupil = length(float2(p.x*2.65, p.y));
colour = lerp(float3(0.002, 0.004, 0.007), colour, smoothstep(0.354-edge, 0.38+edge, pupil));
GlossRoughness = 0.19 + 0.14*smoothstep(0.63, 0.94, r);
float glint = 1-smoothstep(0.05, 0.075+edge, length(p-float2(0.19, 0.27)));
glint += 0.75*(1-smoothstep(0.014, 0.03+edge, length(p-float2(0.28, 0.195))));
IrisLight = colour * (0.28 - 0.24*smoothstep(0.55, 0.66, r)) + glint*1.6;
return colour;
