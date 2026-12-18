// SPDX-License-Identifier: GPL-3.0-only
import { C, S } from "./projection.mjs";
import { transpose } from "./kinematics.mjs";
export function makeRenderer(data, textures, idx, model, surface, isXray) {
  const canvas = document.createElement("canvas");
  canvas.width = idx === 2 ? 640 : 960;
  canvas.height = canvas.width * 0.75;
  canvas.className = "renderLayer";
  const gl = canvas.getContext("webgl2", {
    antialias: false,
    alpha: true,
    premultipliedAlpha: true,
  });
  if (!gl) throw Error("WebGL2 unavailable");
  const program = gl.createProgram();
  function shader(type, src, target = program) {
    let s = gl.createShader(type);
    gl.shaderSource(s, src);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS))
      throw Error(gl.getShaderInfoLog(s));
    gl.attachShader(target, s);
  }
  shader(
    gl.VERTEX_SHADER,
    `#version 300 es
 layout(location=0) in vec3 p;
 layout(location=1) in vec3 normal;
 layout(location=2) in vec2 uv;
 uniform mat3 rotation,cam;
 uniform vec3 shift,origin;
 uniform float zoom;
 out vec3 N;
 out vec2 tc;
 out float depth;
 void main(){
   vec3 v=cam*(rotation*p+shift-origin);
   gl_Position=vec4(v.xy*vec2(.75,1.)*zoom,-v.z*.32,1.);
   N=rotation*normal;tc=uv;depth=v.z;
 }`,
  );
  shader(
    gl.FRAGMENT_SHADER,
    `#version 300 es
 precision highp float;
 precision highp isampler2D;
 uniform vec3 color,eye;
 uniform vec2 viewport;
 uniform sampler2D image;
 uniform isampler2D scene;
 uniform bool textured,ghost,clipScene,bad;
 in vec3 N;
 in vec2 tc;
 in float depth;
 out vec4 pix;
 void main(){
   vec3 n=normalize(N);
   if(dot(n,eye)<0.)n=-n;
   vec3 light=normalize(vec3(.47,-.28,.9));
   float key=max(0.,dot(n,light));
   float rim=pow(max(0.,1.-dot(n,eye)),2.);
   float spec=pow(max(0.,dot(n,normalize(light+eye))),32.);
   if(ghost){
     float alpha=.46+.43*rim;
     if(clipScene){
       vec2 uv=vec2(gl_FragCoord.x/viewport.x,1.-gl_FragCoord.y/viewport.y);
       float z=1000.*depth;
       float gap=z-float(texture(scene,uv).r);
       float cover=smoothstep(2.,32.,gap)*(.58+.42*smoothstep(30.,86.,gap));
       // Attenuate isolated samples where the coarse depth map misses a silhouette.
       if(cover>0.){
         vec2 texel=1./vec2(textureSize(scene,0));
         float support=0.;
         for(int i=0;i<4;i++){
           vec2 offset=vec2(i==0?-1.:i==1?1.:0.,i==2?-1.:i==3?1.:0.);
           float other=z-float(texture(scene,clamp(uv+offset*texel,texel*.5,1.-texel*.5)).r);
           support+=smoothstep(1.,16.,other);
         }
         cover*=smoothstep(.3,3.8,support);
       }
       alpha=cover*(.46+.43*rim*cover);
       rim*=cover;
     }
     vec3 base=bad?vec3(1.,.36+.4*key,.05):vec3(.02+.24*key,.36+.45*key,1.);
     pix=vec4(mix(base,vec3(.91,.99,1.),rim*.85)*alpha,alpha);
   }else{
     vec3 base=textured?texture(image,tc).rgb:color*.86;
     float lighting=.38+.44*key+.08*n.z+.08*max(0.,-n.y)+.12*max(0.,dot(n,eye));
     pix=vec4(base*lighting+vec3(.72,.82,.95)*rim*.16+spec*(textured?.12:.29),1.);
   }
 }`,
  );
  gl.linkProgram(program);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS))
    throw Error(gl.getProgramInfoLog(program));
  gl.useProgram(program);
  gl.uniform2f(
    gl.getUniformLocation(program, "viewport"),
    canvas.width,
    canvas.height,
  );
  gl.enable(gl.DEPTH_TEST);
  const U = {};
  for (const name of "rotation cam shift origin zoom eye color image scene textured ghost clipScene bad".split(
    " ",
  ))
    U[name] = gl.getUniformLocation(program, name);
  gl.uniform1i(U.image, 0);
  gl.uniform1i(U.scene, 1);
  const tex = textures.map((im) => {
    let t = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, t);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, im);
    gl.generateMipmap(gl.TEXTURE_2D);
    return t;
  });
  gl.activeTexture(gl.TEXTURE1);
  const depths = [0, 1, 2].map(() => {
    let t = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, t);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
    gl.texImage2D(
      gl.TEXTURE_2D,
      0,
      gl.R16I,
      480,
      360,
      0,
      gl.RED_INTEGER,
      gl.SHORT,
      null,
    );
    return t;
  });
  function mesh([id, color, t, v, f, uv]) {
    let vao = gl.createVertexArray();
    gl.bindVertexArray(vao);
    let n = new Float32Array(v.length);
    for (let i = 0; i < f.length; i += 3) {
      let a = f[i] * 3,
        b = f[i + 1] * 3,
        c = f[i + 2] * 3;
      let x = v[b] - v[a],
        y = v[b + 1] - v[a + 1],
        z = v[b + 2] - v[a + 2],
        u = v[c] - v[a],
        w = v[c + 1] - v[a + 1],
        r = v[c + 2] - v[a + 2];
      let nx = y * r - z * w,
        ny = z * u - x * r,
        nz = x * w - y * u;
      for (let j = i; j < i + 3; j++) {
        let offset = f[j] * 3;
        n[offset] += nx;
        n[offset + 1] += ny;
        n[offset + 2] += nz;
      }
    }
    for (let j = 0; j < n.length; j += 3) {
      let d = Math.hypot(n[j], n[j + 1], n[j + 2]) || 1;
      for (let k = 0; k < 3; k++) n[j + k] /= d;
    }
    function attrib(index, val, dim) {
      gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(val), gl.STATIC_DRAW);
      gl.enableVertexAttribArray(index);
      gl.vertexAttribPointer(index, dim, gl.FLOAT, false, 0, 0);
    }
    attrib(0, v, 3);
    attrib(1, n, 3);
    if (uv) attrib(2, uv, 2);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gl.createBuffer());
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, new Uint32Array(f), gl.STATIC_DRAW);
    return { id, color, t, vao, count: f.length };
  }
  const arm = data.meshes.map(mesh),
    preview = model.parts
      .filter((part) => part[0])
      .map(([id, v, f]) => mesh([id, [1, 1, 1], -1, v, f]));
  const cameras = [
    [
      [0, 1, 0],
      [-1, 0, 0],
      [0, 0, 1],
    ],
    [
      [0, 1, 0],
      [-S, 0, C],
      [C, 0, S],
    ],
    [
      [-0.8, 0.6, 0],
      [-0.3, -0.4, Math.sqrt(0.75)],
      [0.6 * Math.sqrt(0.75), 0.8 * Math.sqrt(0.75), 0.5],
    ],
  ];
  // Filter premultiplied ghost colour separately from the camera and annotations.
  const soften = gl.createProgram();
  shader(
    gl.VERTEX_SHADER,
    `#version 300 es
 out vec2 uv;
 void main(){
   uv=vec2(float((gl_VertexID<<1)&2),float(gl_VertexID&2));
   gl_Position=vec4(uv*2.-1.,0.,1.);
 }`,
    soften,
  );
  shader(
    gl.FRAGMENT_SHADER,
    `#version 300 es
 precision highp float;
 uniform sampler2D layer;
 in vec2 uv;
 out vec4 pix;
 void main(){
   vec4 c=texture(layer,uv);
   if(c.a<.004){pix=vec4(0.);return;}
   // Opacity already includes the depth fade. Lower coverage gets a wider kernel.
   float nearWeight=1.-smoothstep(.06,.46,c.a);
   vec2 stepUV=vec2(mix(.72,2.65,nearWeight))/vec2(textureSize(layer,0));
   vec4 sum=c*4.;
   sum+=2.*(texture(layer,uv+vec2(stepUV.x,0.))+texture(layer,uv-vec2(stepUV.x,0.))+
            texture(layer,uv+vec2(0.,stepUV.y))+texture(layer,uv-vec2(0.,stepUV.y)));
   sum+=texture(layer,uv+stepUV)+texture(layer,uv-stepUV)+
        texture(layer,uv+vec2(-stepUV.x,stepUV.y))+texture(layer,uv+vec2(stepUV.x,-stepUV.y));
   vec4 soft=sum/16.;
   // Never paint through the foreground at a depth discontinuity.
   soft*=min(1.,c.a*1.15/max(soft.a,.001));
   pix=mix(c,soft,.5+.5*nearWeight);
 }`,
    soften,
  );
  gl.linkProgram(soften);
  if (!gl.getProgramParameter(soften, gl.LINK_STATUS))
    throw Error(gl.getProgramInfoLog(soften));
  const layer = gl.createTexture(),
    fb = gl.createFramebuffer(),
    buffer = gl.createRenderbuffer();
  gl.bindTexture(gl.TEXTURE_2D, layer);
  gl.texStorage2D(gl.TEXTURE_2D, 1, gl.RGBA8, canvas.width, canvas.height);
  for (const k of [gl.TEXTURE_MIN_FILTER, gl.TEXTURE_MAG_FILTER])
    gl.texParameteri(gl.TEXTURE_2D, k, gl.LINEAR);
  for (const k of [gl.TEXTURE_WRAP_S, gl.TEXTURE_WRAP_T])
    gl.texParameteri(gl.TEXTURE_2D, k, gl.CLAMP_TO_EDGE);
  gl.bindFramebuffer(gl.FRAMEBUFFER, fb);
  gl.framebufferTexture2D(
    gl.FRAMEBUFFER,
    gl.COLOR_ATTACHMENT0,
    gl.TEXTURE_2D,
    layer,
    0,
  );
  gl.bindRenderbuffer(gl.RENDERBUFFER, buffer);
  gl.renderbufferStorage(
    gl.RENDERBUFFER,
    gl.DEPTH_COMPONENT24,
    canvas.width,
    canvas.height,
  );
  gl.framebufferRenderbuffer(
    gl.FRAMEBUFFER,
    gl.DEPTH_ATTACHMENT,
    gl.RENDERBUFFER,
    buffer,
  );
  const filterReady =
    gl.checkFramebufferStatus(gl.FRAMEBUFFER) === gl.FRAMEBUFFER_COMPLETE;
  gl.bindFramebuffer(gl.FRAMEBUFFER, null);
  gl.bindTexture(gl.TEXTURE_2D, null);
  function compositeGhost() {
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.bindVertexArray(null);
    gl.useProgram(soften);
    gl.disable(gl.DEPTH_TEST);
    gl.bindTexture(gl.TEXTURE_2D, layer);
    gl.drawArrays(gl.TRIANGLES, 0, 3);
    gl.bindTexture(gl.TEXTURE_2D, null);
    gl.enable(gl.DEPTH_TEST);
    gl.useProgram(program);
  }
  let lastZ = [];
  function draw(view, pose, f, under) {
    const cam = cameras[view];
    if (under) {
      draw(view, under);
      if (isXray()) gl.clear(gl.DEPTH_BUFFER_BIT);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
    } else gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.uniformMatrix3fv(U.cam, false, transpose(cam).flat());
    gl.uniform3fv(U.eye, cam[2]);
    gl.uniform1f(U.zoom, view === 2 ? 2 / 1.12 : 4);
    gl.uniform3fv(
      U.origin,
      view === 2 ? [-0.24, 0.04, 1.23] : [-0.03, 0.1, 1.076],
    );
    gl.uniform1i(U.ghost, !!f);
    gl.uniform1i(U.bad, !!f && f.error > 0.008);
    let z = f && surface(view);
    const filter = !!z && filterReady && !under;
    if (filter) {
      gl.bindFramebuffer(gl.FRAMEBUFFER, fb);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    }
    gl.uniform1i(U.clipScene, !!z);
    gl.activeTexture(gl.TEXTURE1);
    gl.bindTexture(gl.TEXTURE_2D, depths[view]);
    if (z && z !== lastZ[view]) {
      gl.texSubImage2D(
        gl.TEXTURE_2D,
        0,
        0,
        0,
        480,
        360,
        gl.RED_INTEGER,
        gl.SHORT,
        z,
      );
      lastZ[view] = z;
    }
    gl.activeTexture(gl.TEXTURE0);
    for (let part of f ? preview : arm) {
      let m = pose[part.id];
      gl.bindVertexArray(part.vao);
      gl.uniformMatrix3fv(U.rotation, false, m[0]);
      gl.uniform3fv(U.shift, m[1]);
      gl.uniform3fv(U.color, part.color);
      gl.uniform1i(U.textured, part.t >= 0);
      gl.bindTexture(gl.TEXTURE_2D, tex[Math.max(0, part.t)]);
      gl.drawElements(gl.TRIANGLES, part.count, gl.UNSIGNED_INT, 0);
    }
    if (filter) compositeGhost();
    if (under) gl.disable(gl.BLEND);
    return canvas;
  }
  return { draw, gl, canvas };
}
