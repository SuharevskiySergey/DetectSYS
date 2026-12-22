// UV.x wraps the socket; UV.y stays on the same ring throughout extension.
float v=saturate(FilmUV.y);
float a=FilmUV.x*6.28318531;
float flow=sin(3*a+v*6.7)+.47*sin(8*a-v*11.6)+.23*sin(13*a+v*18.);
float marbling=sin(5*a+v*7.+flow*2.1)*.5+.31*sin(14*a-v*14.+flow*2.8)+.19*sin(31*a+v*41.+flow*4.);
float u=FilmUV.x*7.+.09*flow+.024*sin(15.*a+v*18.+flow)+.008*sin(29.*a-39.*v);
float aa=clamp(.53*fwidth(u),.001,.24);
float large=0.,small=0.,halo=0.,shine=0.;
[unroll] for(int j=0;j<2;j++){
    float id=floor(u)+float(j);
    float seed=frac(sin((id-7.*floor(id/7.))*37.51+3.41)*153.75);
    float path=id+.22*(seed-.5)+.11*sin(v*8.+seed*37.)+.047*sin(v*19.+seed*11.)+.013*sin(v*44.+seed*56.);
    float dx=u-path;
    float rad=(.041+.036*seed)*(1.-.62*v)*(.93+.13*sin(11.*v+seed*29.));
    float d=abs(dx);
    float trunk=1.-smoothstep(rad*.43-aa,rad+aa,d);
    trunk*=1.-smoothstep(.65+.24*seed,1.09,v);
    large=max(large,trunk);
    halo=max(halo,1.-smoothstep(0.,rad*2.6+aa,d));
    shine=max(shine,1.-smoothstep(0.,rad*.43+aa,abs(dx+rad*.81)));
    [unroll] for(int b=0;b<3;b++){
        float r=frac(seed*3.8+float(b)*.3819);
        float start=.04+.225*float(b)+.15*r;
        float len=.25+.22*r;
        float t=saturate((v-start)/len);
        float side=frac(float(b)*.5+seed)>.5?1.:-1.;
        float x=dx-side*(t*(.34+.21*r)+.039*sin(t*9.+r*12.)*sin(t*3.14159)+.017*sin(t*21.)*t);
        float w=rad*.52*(1.-.76*t);
        float mask=smoothstep(-.022,.028,v-start)*(1.-smoothstep(.71,1.,t));
        small=max(small,(1.-smoothstep(.25*w-aa,w+aa,abs(x)))*mask*min(1.,w/(aa+.0001)*1.75));
        float q=saturate((t-.32-.14*r)*1.9);
        float twig=x+side*(.21*q+.016*sin(q*11.));
        small=max(small,(1.-smoothstep(-aa,.013+aa,abs(twig)))*smoothstep(0.,.13,q)*(1.-smoothstep(.52,1.,q))*min(1.,.017/aa));
    }
}
float fibres=.5+.5*sin(71.*a+v*17.+flow*3.7+marbling*4.);
float3 flesh=lerp(float3(.285,.008,.018),float3(.78,.064,.058),saturate(.5+.32*marbling+.077*flow+.07*fibres));
flesh*=.84+.16*sin(v*3.14159);
flesh=lerp(flesh,float3(.215,.002,.013),.65*halo);
flesh=lerp(flesh,float3(.123,.002,.012),.89*small);
flesh=lerp(flesh,float3(.047,.0011,.009),.96*large);
flesh+=float3(.114,.015,.016)*shine*(1.-large);
FilmRoughness=clamp(.312+.036*marbling-.099*halo-.045*small,.17,.38);
return flesh;
