// SPDX-License-Identifier: Apache-2.0
layout(location=0) in vec3 point;
layout(location=1) in vec3 normal;
layout(location=2) in vec2 coord;
uniform mat4 camera,transform;
out vec3 n;
out vec2 uv;
void main(){
    gl_Position=camera*transform*vec4(point,1.);
    n=mat3(transform)*normal;
    uv=coord;
}
