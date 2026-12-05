// Adapt the authored UGV presentation mesh; physics and metre envelopes stay
// in the run's platform profile. +X is forward, Y is up, Z is lateral.
export function trackedUGV(THREE, source, size) {
  const model=source.clone(true), [length,width,height]=size;
  const remove=[];
  model.traverse(object=>{if(object.isMesh&&['rubber','alloy'].includes(object.name))remove.push(object);});
  for(const object of remove)object.removeFromParent();
  const tracks=new THREE.Group();tracks.name='ugv-tracked-undercarriage';
  const rubber=new THREE.MeshStandardMaterial({color:'#263334',roughness:.95});
  const metal=new THREE.MeshStandardMaterial({color:'#637475',roughness:.8});
  const radius=height*.22, centerY=radius+.008, half=length*.34, depth=width*.15;
  function outline(r,hole=false){
    const shape=hole?new THREE.Path():new THREE.Shape();
    shape.moveTo(-half,centerY-r);shape.lineTo(half,centerY-r);
    shape.absarc(half,centerY,r,-Math.PI/2,Math.PI/2,false);
    shape.lineTo(-half,centerY+r);shape.absarc(-half,centerY,r,Math.PI/2,Math.PI*1.5,false);
    return shape;
  }
  for(const side of [-1,1]){
    const shape=outline(radius);shape.holes.push(outline(radius*.72,true));
    const geometry=new THREE.ExtrudeGeometry(shape,{depth,steps:1,bevelEnabled:false,curveSegments:16});
    const belt=new THREE.Mesh(geometry,rubber);belt.name='continuous-track-'+side;
    belt.position.z=side>0?width/2-depth:-width/2;tracks.add(belt);
    const z=side*(width/2-depth/2);
    for(let i=0;i<5;i++){
      const wheel=new THREE.Mesh(new THREE.CylinderGeometry(radius*.7,radius*.7,depth*.85,16),metal);
      wheel.rotation.x=Math.PI/2;wheel.position.set(-half+i*half/2,centerY,z);tracks.add(wheel);
    }
    for(let i=0;i<18;i++)for(const top of [-1,1]){
      const tread=new THREE.Mesh(new THREE.BoxGeometry(length*.025,height*.035,depth*1.04),metal);
      tread.position.set(-half+i*half*2/17,centerY+top*radius,z);tracks.add(tread);
    }
  }
  model.add(tracks);model.userData.presentationShape='tracked';
  return model;
}
