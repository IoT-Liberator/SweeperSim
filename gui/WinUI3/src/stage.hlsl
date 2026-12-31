// SPDX-License-Identifier: Apache-2.0
// The Rust structs of the same names are in constant_buffers.rs.
cbuffer SceneConstants : register(b0) {
  row_major float4x4 projection;
  row_major float4x4 joints[32];
  float4 eye;
  float4 background;
};
cbuffer PartConstants : register(b1) {
  float4 paint;
  float3 glow;
  float metalness;
  float roughness;
  float lift;
  uint link;
  int image;
};
cbuffer DotConstants : register(b2) {
  float4 echo_colour;
  float3 mirrored_colour;
  float dot_nearer;
  float2 dot_size;
  float2 dot_unused;
};
cbuffer SweptConstants : register(b3) {
  float4 floor_colour;
  float floor_grow;
  float floor_fade;
  float2 floor_unused;
};
Texture2D decal : register(t0);
SamplerState filtered : register(s0);
struct Vertex {
  float3 position : POSITION;
  float3 normal : NORMAL;
  float2 uv : TEXCOORD0;
};
struct Fragment {
  float4 pos : SV_POSITION;
  float3 normal : NORMAL;
  float4 color : COLOR0;
  float2 uv : TEXCOORD0;
};
Fragment vs(Vertex v) {
  Fragment o=(Fragment)0;
  float4 w=mul(float4(v.position,1),joints[link]);
  o.pos=mul(w,projection);
  o.uv=v.uv;
  o.normal=mul(float4(v.normal,0),joints[link]).xyz;
  return o;
}
// A point of the cloud as a square, in the colour of an echo or of a mirrored
// one.
Fragment dots(float3 position : POSITION, uint kind : BLENDINDICES0, uint corner : SV_VertexID) {
  Fragment o=(Fragment)0;
  o.pos=mul(float4(position,1),projection);
  o.pos.xy+=(float2(corner&1,corner>>1)-.5)*dot_size*o.pos.w;
  o.pos.z-=dot_nearer*o.pos.w;
  o.color=float4(kind!=0 ? mirrored_colour : echo_colour.rgb,1);
  return o;
}
// What lies over a scene's mesh, and a mesh of flat triangles.
Fragment loose(float3 position : POSITION, float4 color : COLOR0) {
  Fragment o=(Fragment)0;
  o.pos=mul(float4(position,1),projection);
  o.color=color;
  return o;
}
// The floor the brushes have swept, fading towards its edge.
Fragment swept(float3 position : POSITION, float2 off : TEXCOORD0) {
  Fragment o=(Fragment)0;
  o.pos=mul(float4(position.xy+off*floor_grow,position.z,1),projection);
  o.color=float4(floor_colour.rgb,floor_colour.a*(1-floor_fade*dot(off,off)));
  return o;
}
float4 unlit(Fragment input) : SV_TARGET {
  return input.color;
}
float4 ps(Fragment input) : SV_TARGET {
  float3 base=paint.rgb;
  float opacity=paint.a;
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
  float gloss=1-roughness;
  float spec=pow(saturate(dot(normalize(key+v),n)),32+gloss*76);
  float3 reflection=reflect(-v,n);
  float strip=smoothstep(.78,.93,abs(reflection.y))*.22;
  float3 c=base*light+lerp(float3(.84,.91,1),base,metalness)*((.038+.28*gloss)*spec+rim*(.065+.075*gloss)+strip*gloss);
  c+=float3(.012,.017,.024)*saturate(n.z);
  float night=lift*(1-smoothstep(.15,.55,background.g));
  float graphite=1-smoothstep(.06,.48,max(base.r,max(base.g,base.b)));
  float sheen=pow(saturate(dot(normalize(float3(-.25,.42,.27)+v),n)),9);
  c+=night*graphite*float3(.84,.9,1)*(.076+.12*rim+.075*sheen+.09*gloss);
  return float4(saturate(c+glow),opacity);
}
