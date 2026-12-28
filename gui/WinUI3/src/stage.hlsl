// SPDX-License-Identifier: Apache-2.0
cbuffer Scene : register(b0) {
  row_major float4x4 vp;
  row_major float4x4 bone[32];
  float4 eye;
  float4 background;
};
cbuffer Group : register(b1) {
  uint start, lengthOfPart, link;
  int image;
  float4 paint;
  float3 glow;
  float metal;
  float rough;
  float lift;
  float2 pad;
};
Texture2D decal : register(t0);
SamplerState filtered : register(s0);
struct Vertex {
  float3 position : POSITION;
  float3 normal : NORMAL;
  float4 color : COLOR0;
  uint joint : BLENDINDICES0;
  float2 uv : TEXCOORD0;
};
struct Fragment {
  float4 pos : SV_POSITION;
  float3 normal : NORMAL;
  float4 color : COLOR0;
  float2 uv : TEXCOORD0;
};
Fragment vs(Vertex v) {
  Fragment o;
  uint slot=lengthOfPart>0 ? link : v.joint;
  float4 w=mul(float4(v.position,1),bone[slot]);
  o.pos=mul(w,vp);
  o.uv=v.uv;
  o.color=lengthOfPart>0 ? paint : v.color;
  o.normal=mul(float4(v.normal,0),bone[slot]).xyz;
  return o;
}
// A point of the cloud as a square: its colour in paint or glow, how much
// nearer it is drawn in metal, and its size in pad.
Fragment dots(float3 position : POSITION, uint kind : BLENDINDICES0, uint corner : SV_VertexID) {
  Fragment o=(Fragment)0;
  o.pos=mul(float4(position,1),vp);
  o.pos.xy+=(float2(corner&1,corner>>1)-.5)*pad*o.pos.w;
  o.pos.z-=metal*o.pos.w;
  o.color=float4(kind!=0 ? glow : paint.rgb,1);
  return o;
}
// What lies over a scene's mesh, and a mesh of flat triangles.
Fragment loose(float3 position : POSITION, float4 color : COLOR0) {
  Fragment o=(Fragment)0;
  o.pos=mul(float4(position,1),vp);
  o.color=color;
  return o;
}
// The floor the brushes have swept: the colour in paint, how far off moves a
// corner in metal, and how much of the opacity it takes in rough.
Fragment swept(float3 position : POSITION, float2 off : TEXCOORD0) {
  Fragment o=(Fragment)0;
  o.pos=mul(float4(position.xy+off*metal,position.z,1),vp);
  o.color=float4(paint.rgb,paint.a*(1-rough*dot(off,off)));
  return o;
}
float4 unlit(Fragment input) : SV_TARGET {
  return input.color;
}
float4 ps(Fragment input) : SV_TARGET {
  float3 base=input.color.rgb;
  float opacity=lengthOfPart>0 ? input.color.a : 1;
  if (image>=0) {
    float4 sampleColor=decal.Sample(filtered,input.uv);
    base*=sampleColor.rgb;
    opacity*=sampleColor.a;
    clip(opacity-.01);
  }
  float3 n=normalize(input.normal);
  float3 v=normalize(eye.xyz);
  if(dot(n,v)<0) n=-n;
  float3 key=normalize(float3(.45,-.58,.95)+.35*v);
  float3 fill=normalize(float3(-.84,.55,.44));
  float light=.56+.28*saturate(dot(n,key))+.13*saturate(dot(n,fill))+.15*saturate(dot(n,v));
  // A low softbox lets the tread and the bottom plate read from below.
  light+=.17*saturate(-v.z)*saturate(-n.z);
  float rim=pow(1-saturate(dot(n,v)),3);
  float gloss=lengthOfPart>0 ? 1-rough : input.color.a;
  float spec=pow(saturate(dot(normalize(key+v),n)),32+gloss*76);
  float3 reflection=reflect(-v,n);
  float strip=smoothstep(.78,.93,abs(reflection.y))*.22;
  float3 c=base*light+lerp(float3(.84,.91,1),base,metal)*((.038+.28*gloss)*spec+rim*(.065+.075*gloss)+strip*gloss);
  c+=float3(.012,.017,.024)*saturate(n.z);
  float night=lift*(1-smoothstep(.15,.55,background.g));
  float graphite=1-smoothstep(.06,.48,max(base.r,max(base.g,base.b)));
  float sheen=pow(saturate(dot(normalize(float3(-.25,.42,.27)+v),n)),9);
  c+=night*graphite*float3(.84,.9,1)*(.076+.12*rim+.075*sheen+.09*gloss);
  return float4(saturate(c+glow),opacity);
}
