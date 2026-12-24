// Display MuJoCo's link transforms. Only the viewpoint is controlled locally.
const surface = `#version 300 es
layout(location=0) in vec3 vertex;
layout(location=1) in vec3 normal;
layout(location=2) in vec3 tint;
layout(location=3) in float bone;
layout(location=4) in float led;
uniform mat4 links[17];

uniform vec3 camera, right, forward;
uniform bool floorPass;
out vec3 world, n, color;
flat out float lamp;

void main() {
  if (floorPass) {
    world = vec3((gl_VertexID == 1 ? 8. : -4.), (gl_VertexID == 2 ? 8. : -4.), 0.);
  } else {
    mat4 body = links[int(bone)];
    vec3 local = vertex * .00001;
    world = (body * vec4(local, 1.)).xyz;
    n = mat3(body) * normal;
    color = tint;
    lamp = led;
  }
  vec3 ray = world-camera;
  float z = dot(ray, forward);
  vec2 xy = vec2(dot(ray,right), dot(ray,cross(right,forward)));
  gl_Position = vec4(xy * 2.95, z * 1.005 - .02005, z);
}`

const lighting = `#version 300 es
precision highp float;
in vec3 world, n, color;
flat in float lamp;
out vec4 pixel;
uniform vec3 camera, ring;
uniform bool cutaway, showcase;
uniform vec2 leftFoot, rightFoot, origin;
uniform bool floorPass;

float blur(vec2 p, vec2 scale) {
  vec2 q = p / scale;
  return exp(-dot(q,q));
}
void main() {
  if (floorPass) {
    vec2 p = world.xy - origin;
    float shadow = .17 * blur(p-vec2(.054,.048), vec2(.108,.077))
                 + .09 * blur(p,vec2(.085,.075));
    vec2 l=world.xy-leftFoot, r=world.xy-rightFoot;
    shadow += .23 * (blur(l,vec2(.031,.045))+blur(r,vec2(.031,.045)));
    vec2 inset=vec2(.0095,.019);
    float contact=min(length(max(abs(l)-inset,vec2(0))),length(max(abs(r)-inset,vec2(0))));
    shadow += .33*(1.-smoothstep(.013,.026,contact));
    float fade=smoothstep(.04,.55,length(p));
    vec3 floorColor=mix(vec3(.81,.856,.826),vec3(.875,.902,.886),fade);
    floorColor=mix(floorColor, vec3(.875,.902,.886), smoothstep(.055,.185,length(p)));
    pixel=showcase ? vec4(0.,0.,0.,min(1.,shadow*1.35)) : vec4(floorColor * (1.-shadow), 1.);
    return;
  }
  if(cutaway && ((!showcase && lamp == 1.) || lamp == 2.)) discard;
  vec3 N=normalize(n), V=normalize(camera-world);
  vec3 L=normalize(vec3(-.6,-.75,1.)), R=normalize(vec3(.55,.45,.72));
  float fill=max(0.,dot(N,L)), rim=max(0.,dot(N,R));
  float edge=pow(1.-clamp(dot(N,V),0.,1.),4.);
  vec3 H=normalize(V+L);
  float spec=pow(max(0.,dot(N,H)),50.);
  float strip=pow(max(0.,dot(normalize(V+R),N)),28.);
  float smoothness=smoothstep(.05,.4,color.g);
  vec3 base=color * (.72 + .35*fill + .09*N.z + .12*rim);
  base+= (.04+.09*smoothness)*spec + vec3(.87,1.,.98)*(.17*strip+.16*edge*(rim+.27));
  vec3 porcelain = color*(.76+.255*fill+.08*N.z+.11*rim);
  porcelain += vec3(.06)*spec+vec3(.13)*strip;
  base=mix(base,porcelain,smoothstep(.72,.93,color.g));
  base+=vec3(.05,.06,.085)*pow(max(0.,dot(N,normalize(V+vec3(-.25,-.4,1.)))),12.)*(1.-smoothness);
  if(showcase) {
    vec3 sideLight=normalize(vec3(.2,.82,.6));
    float glow=pow(1.-clamp(dot(N,V),0.,1.),2.);
    base=base*1.22 + (.25*glow+.10*max(dot(N,sideLight),0.))*vec3(.86,1.,.72);
    base+=vec3(.10,.12,.17)*max(0.,dot(N,R));
  }
  if (lamp == 1.) base=ring*1.08+vec3(.105)*fill;
  pixel=vec4(base,1.);
}`

function program(gl) {
  const p = gl.createProgram()
  for (const [type, source] of [[gl.VERTEX_SHADER, surface], [gl.FRAGMENT_SHADER, lighting]]) {
    const s = gl.createShader(type)
    gl.shaderSource(s, source)
    gl.compileShader(s)
    if (!gl.getShaderParameter(s,gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(s))
    gl.attachShader(p,s)
  }
  gl.linkProgram(p)
  if (!gl.getProgramParameter(p,gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(p))
  gl.useProgram(p)
  return p
}

// Normalized quaternion interpolation, choosing the short arc across the sign seam.
function blend(out, a, b, t) {
  for (let i=0,k=0; i<a.length; i+=7,k+=16) {
    let sign=0
    for (let j=i+3;j<i+7;j++) sign+=a[j]*b[j]
    const u=sign<0 ? -t : t
    let w=a[i+3]*(1-t)+b[i+3]*u, x=a[i+4]*(1-t)+b[i+4]*u
    let y=a[i+5]*(1-t)+b[i+5]*u, z=a[i+6]*(1-t)+b[i+6]*u
    const f=2/(w*w+x*x+y*y+z*z)
    out[k]=1-f*(y*y+z*z); out[k+1]=f*(x*y+w*z); out[k+2]=f*(x*z-w*y)
    out[k+4]=f*(x*y-w*z); out[k+5]=1-f*(x*x+z*z); out[k+6]=f*(y*z+w*x)
    out[k+8]=f*(x*z+w*y); out[k+9]=f*(y*z-w*x); out[k+10]=1-f*(x*x+y*y)
    for (let j=0;j<3;j++) out[k+12+j]=a[i+j]*(1-t)+b[i+j]*t
    out[k+15]=1
  }
}

const presets={portrait:[.36,.135], front:[0,.035], side:[Math.PI/2,.055], rear:[Math.PI+.36,.15]}

export async function showRobot(canvas, onFPS, onFailure, playback=null) {
  const showcase=playback && playback.showcase!==false
  const gl=canvas.getContext('webgl2',{alpha:!!showcase,antialias:true})
  if (!gl) throw Error('WebGL 2 unavailable')
  const p=program(gl)
  const locations={}
  const loc=name=>locations[name]??=gl.getUniformLocation(p,name)
  const packet=playback ? playback.mesh : await (await fetch('/mesh?v=1')).arrayBuffer()
  const [count,bones]=new Uint32Array(packet,0,2)
  if (bones!==17) throw Error('Unexpected skeleton')
  gl.bindBuffer(gl.ARRAY_BUFFER,gl.createBuffer())
  gl.bufferData(gl.ARRAY_BUFFER,new Uint8Array(packet,8,count*16),gl.STATIC_DRAW)
  for(const [index,size,type,normalized,offset] of [
    [0,3,gl.SHORT,false,0], [1,3,gl.BYTE,true,6], [2,3,gl.UNSIGNED_BYTE,true,9],
    [3,1,gl.UNSIGNED_BYTE,false,12], [4,1,gl.UNSIGNED_BYTE,false,13]
  ]){
    gl.enableVertexAttribArray(index)
    gl.vertexAttribPointer(index,size,type,normalized,16,offset)
  }
  const elements=new Uint32Array(packet,8+count*16)
  const triangles=elements.length
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,gl.createBuffer())
  gl.bufferData(gl.ELEMENT_ARRAY_BUFFER,elements,gl.STATIC_DRAW)
  gl.uniform1i(loc('showcase'), showcase ? 1 : 0)
  if (showcase) gl.clearColor(0,0,0,0)
  else gl.clearColor(.875,.902,.886,1)
  gl.enable(gl.DEPTH_TEST)
  const links=new Float32Array(16*bones)
  const history=[]
  let lag, lastTime, lastFrame=performance.now(), frames=0, measured=lastFrame
  let [az,el]=presets.portrait, radius=.58, targetAz=az, targetEl=el, zoom=radius
  let dragging=null
  canvas.onpointerdown=e=>{
    canvas.setPointerCapture(e.pointerId)
    dragging=[e.clientX,e.clientY,targetAz,targetEl]
  }
  canvas.onpointermove=e=>{
    if(!dragging)return
    targetAz=dragging[2]-(e.clientX-dragging[0])*.009
    targetEl=Math.min(1.25,Math.max(-.09,dragging[3]+(e.clientY-dragging[1])*.007))
  }
  canvas.onlostpointercapture=()=>dragging=null
  canvas.onwheel=e=>{
    if(showcase && !e.ctrlKey) return
    e.preventDefault()
    zoom=Math.min(.85,Math.max(.285,zoom*Math.exp(e.deltaY*.001)))
  }

  const source=playback ? null : new EventSource('/live')
  let stopped=false
  const stop=()=>{stopped=true;source?.close();onFailure()}
  canvas.addEventListener('webglcontextlost',stop)
  if(source) source.onmessage=event=>{
    const f=JSON.parse(event.data), now=performance.now()/1000
    if(!history.length || f.t<history.at(-1).t || f.t-history.at(-1).t>.5) {
      history.length=0
      lag=now-f.t+.085
      lastTime=f.t
    }
    lag+=.035*(now-f.t+.085-lag)
    history.push(f)
    if(history.length>20) history.shift()
  }
  function livePair(now){
    const target=Math.max(lastTime,now/1000-lag)
    lastTime=target
    while(history.length>2 && history[1].t<target) history.shift()
    const a=history[0], b=history[1]||a
    const t=Math.max(0,Math.min(1,(target-a.t)/(b.t-a.t || 1)))
    return [a,b,t]
  }
  function draw(now){
    if(stopped || source?.readyState===EventSource.CLOSED)return
    requestAnimationFrame(draw)
    if(document.hidden || (!playback && !history.length))return
    const pair = playback ? playback.frame(now) : livePair(now)
    if(!pair)return
    const [a,b,t]=pair
    blend(links,a.links,b.links,t)
    const size=Math.round(Math.min(1350,canvas.clientWidth*window.devicePixelRatio))
    if (canvas.width!==size) {
      canvas.width=canvas.height=size
      gl.viewport(0,0,size,size)
    }
    const gain=1-Math.exp(-(now-lastFrame)/85)
    az+=Math.atan2(Math.sin(targetAz-az), Math.cos(targetAz-az))*gain
    el+=(targetEl-el)*gain
    radius+=(zoom-radius)*gain
    const x=Math.sin(az)*Math.cos(el),y=-Math.cos(az)*Math.cos(el),z=Math.sin(el)
    // Follow the midpoint of the two supports, preserving trunk sway.
    const left=6*16+12, right=11*16+12
    let cx=(links[left]+links[right])/2, cy=(links[left+1]+links[right+1])/2
    if(playback && !showcase){
      // Keep the robot in frame when the upper body leaves the support polygon.
      const head=15*16+12
      cx+=.45*(links[head]-cx);cy+=.45*(links[head+1]-cy)
    }
    const focus=.163 + .078*Math.max(0,(.58-radius)/.270)
    gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT)
    gl.uniform3f(loc('camera'),cx+radius*x,cy+radius*y,focus+radius*z)
    gl.uniform3f(loc('forward'),-x,-y,-z)
    gl.uniform3f(loc('right'),Math.cos(az),Math.sin(az),0)
    gl.uniform2f(loc('origin'),cx,cy)
    gl.uniform2f(loc('leftFoot'),links[left]-.016,links[left+1]-.005)
    gl.uniform2f(loc('rightFoot'),links[right]+.016,links[right+1]-.005)
    gl.uniform1i(loc('floorPass'),1)
    gl.drawArrays(gl.TRIANGLES,0,3)
    gl.uniform1i(loc('floorPass'),0)
    gl.uniform3fv(loc('ring'),a.led.map((v,i)=>v+(b.led[i]-v)*t))
    gl.uniform1i(loc('cutaway'),document.getElementById('cutaway')?.getAttribute('aria-pressed')==='true'?1:0)
    gl.uniformMatrix4fv(loc('links[0]'),false,links)
    gl.enable(gl.CULL_FACE)
    gl.drawElements(gl.TRIANGLES,triangles,gl.UNSIGNED_INT,0)
    gl.disable(gl.CULL_FACE)
    if(!frames)canvas.hidden=false
    frames++
    if(now-measured>=1000) {
      onFPS(Math.round(frames*1000/(now-measured)))
      frames=0;measured=now
    }
    lastFrame=now
  }
  requestAnimationFrame(draw)
  return name=>{[targetAz,targetEl]=presets[name];zoom=.58}
}
