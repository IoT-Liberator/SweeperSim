// SPDX-License-Identifier: Apache-2.0
in vec3 n;
in vec2 uv;
uniform vec3 eye,emission;
uniform vec4 paint;
uniform float metal,rough;
// 1 for a robot, whose dark parts a dark window lifts; 0 for a house, whose
// colours come out as they are. `ground` is the green of what is cleared to.
uniform float lift,ground;
uniform sampler2D decal;
uniform bool textured;
out vec4 outColor;
void main(){
    vec4 ink=paint;
    if(textured) ink*=texture(decal,uv);
    if(ink.a<.01) discard;
    vec3 N=normalize(n);
    if(dot(N,eye)<0.) N=-N;
    vec3 key=normalize(vec3(.45,-.58,.95)+.35*eye);
    vec3 fill=normalize(vec3(-.84,.55,.44));
    float diffuse=.56+.28*max(0.,dot(N,key))+.13*max(0.,dot(N,fill))+.15*max(0.,dot(N,eye));
    diffuse+=.17*max(0.,-eye.z)*max(0.,-N.z);
    float rim=pow(1.-clamp(dot(N,eye),0.,1.),3.);
    float gloss=1.-rough;
    float spec=pow(max(0.,dot(normalize(key+eye),N)),32.+gloss*76.);
    float strip=smoothstep(.78,.93,abs(reflect(-eye,N).y))*.22;
    vec3 shine=mix(vec3(.84,.91,1.),ink.rgb,metal);
    vec3 rgb=ink.rgb*diffuse+shine*((.038+.28*gloss)*spec+rim*(.065+.075*gloss)+strip*gloss);
    rgb+=vec3(.012,.017,.024)*max(0.,N.z);
    float night=lift*(1.-smoothstep(.15,.55,ground));
    float graphite=1.-smoothstep(.06,.48,max(ink.r,max(ink.g,ink.b)));
    float sheen=pow(clamp(dot(normalize(vec3(-.25,.42,.27)+eye),N),0.,1.),9.);
    rgb+=night*graphite*vec3(.84,.9,1.)*(.076+.12*rim+.075*sheen+.09*gloss);
    outColor=vec4(rgb+emission,ink.a);
}
