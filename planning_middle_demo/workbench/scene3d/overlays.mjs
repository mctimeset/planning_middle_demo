export const overlayStyle=Object.freeze({boundaryPx:4,fullTrailPx:3,recentTrailPx:2,fillOpacity:.14});

export function wideLine(THREE,points,color,width,viewport,near,overlay=false){
  const geometry=new THREE.InstancedBufferGeometry();
  geometry.setAttribute('position',new THREE.Float32BufferAttribute([0,-1,0,1,-1,0,0,1,0,1,1,0],3));
  geometry.setIndex([0,1,2,2,1,3]);
  const starts=[],ends=[];
  for(let index=1;index<points.length;index++){
    starts.push(...points[index-1]);ends.push(...points[index]);
  }
  geometry.setAttribute('segmentStart',new THREE.InstancedBufferAttribute(new Float32Array(starts),3));
  geometry.setAttribute('segmentEnd',new THREE.InstancedBufferAttribute(new Float32Array(ends),3));
  geometry.instanceCount=Math.max(0,points.length-1);
  geometry.boundingBox=new THREE.Box3().setFromPoints(points.map(point=>new THREE.Vector3(...point)));
  const tint=new THREE.Color(color);
  const material=new THREE.ShaderMaterial({
    uniforms:{tint:{value:tint},width:{value:width},viewport:{value:viewport},near:{value:near}},
    depthTest:!overlay,depthWrite:false,side:THREE.DoubleSide,toneMapped:false,
    vertexShader:`
      #include <common>
      #include <logdepthbuf_pars_vertex>
      attribute vec3 segmentStart;
      attribute vec3 segmentEnd;
      uniform vec2 viewport;
      uniform float width;
      uniform float near;
      void main(){
        vec4 startView=modelViewMatrix*vec4(segmentStart,1.0);
        vec4 endView=modelViewMatrix*vec4(segmentEnd,1.0);
        float plane=-near*1.01;
        if(startView.z>plane&&endView.z>plane){gl_Position=vec4(2.0,2.0,2.0,1.0);return;}
        if(startView.z>plane)startView=mix(startView,endView,(plane-startView.z)/(endView.z-startView.z));
        if(endView.z>plane)endView=mix(endView,startView,(plane-endView.z)/(startView.z-endView.z));
        vec4 startClip=projectionMatrix*startView;
        vec4 endClip=projectionMatrix*endView;
        vec2 direction=(endClip.xy/endClip.w-startClip.xy/startClip.w)*viewport;
        vec2 normal=vec2(-direction.y,direction.x)/max(length(direction),0.00001);
        gl_Position=mix(startClip,endClip,position.x);
        gl_Position.xy+=normal*position.y*width/viewport*gl_Position.w;
        #include <logdepthbuf_vertex>
      }`,
    fragmentShader:`
      #include <logdepthbuf_pars_fragment>
      uniform vec3 tint;
      void main(){
        gl_FragColor=vec4(tint,1.0);
        #include <logdepthbuf_fragment>
        #include <colorspace_fragment>
      }`
  });
  material.color=tint;
  const mesh=new THREE.Mesh(geometry,material);mesh.frustumCulled=false;
  mesh.renderOrder=overlay?4:2;mesh.raycast=()=>{};
  return mesh;
}

export function regionFill(THREE,polygon,color){
  const shape=new THREE.Shape(polygon.map(point=>new THREE.Vector2(point[0],point[1])));
  const geometry=new THREE.ShapeGeometry(shape);geometry.rotateX(-Math.PI/2);
  const material=new THREE.MeshBasicMaterial({color,transparent:true,opacity:overlayStyle.fillOpacity,
    depthTest:false,depthWrite:false,side:THREE.DoubleSide});
  const mesh=new THREE.Mesh(geometry,material);mesh.position.y=.22;mesh.renderOrder=3;
  return mesh;
}
