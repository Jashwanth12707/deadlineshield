import {useEffect, useRef, useState} from 'react';
import * as THREE from 'three';
import {GLTFLoader} from 'three/examples/jsm/loaders/GLTFLoader.js';
import type {VehiclePacket} from './types';

export default function RoadScene({state,stale}:{state?:VehiclePacket['state'];stale:boolean}) {
  const host = useRef<HTMLDivElement>(null);
  const latest = useRef(state);
  latest.current = state;
  const [error,setError] = useState('');
  useEffect(()=>{
    if (!host.current) return;
    const container = host.current;
    let renderer:THREE.WebGLRenderer;
    try { renderer = new THREE.WebGLRenderer({antialias:true}); }
    catch { setError('3D rendering unavailable. Vehicle measurements remain available below.'); return; }
    renderer.setPixelRatio(Math.min(devicePixelRatio,2));
    renderer.setClearColor(0x18202a);
    renderer.setSize(container.clientWidth,container.clientHeight);
    container.appendChild(renderer.domElement);
    const scene = new THREE.Scene();
    scene.fog = new THREE.Fog(0x18202a,65,150);
    const camera = new THREE.PerspectiveCamera(48,container.clientWidth/Math.max(1,container.clientHeight),.1,250);
    scene.add(new THREE.HemisphereLight(0xffffff,0x39434b,2.4));
    const light = new THREE.DirectionalLight(0xffffff,3);
    light.position.set(10,25,10);
    scene.add(light);
    const geometries:THREE.BufferGeometry[] = [];
    const materials:THREE.Material[] = [];
    function box(w:number,h:number,d:number,color:number) {
      const geometry = new THREE.BoxGeometry(w,h,d);
      const material = new THREE.MeshStandardMaterial({color,roughness:.85});
      geometries.push(geometry);materials.push(material);
      return new THREE.Mesh(geometry,material);
    }
    const ground=box(600,.2,320,0x28313a); ground.position.y=-.2;scene.add(ground);
    const road=box(10.5,.08,300,0x41464e);scene.add(road);
    const edges=[-5.25,5.25].map(x=>{const m=box(.10,.02,300,0xe4e7eb);m.position.set(x,.06,0);scene.add(m);return m});
    const stripes:THREE.Mesh[]=[];
    for (const x of [-1.75,1.75]) for(let i=0;i<30;i++) {
      const stripe=box(.12,.02,3,0xc4cbd3);stripe.position.set(x,.06,i*8-160);scene.add(stripe);stripes.push(stripe);
    }
    const posts:THREE.Mesh[]=[];
    for(let i=0;i<24;i++)for(const x of [-6.4,6.4]){
      const post=box(.18,.8,.18,0xbac5d1);post.position.set(x,.4,i*12-170);scene.add(post);posts.push(post);
    }
    const ego=new THREE.Group();scene.add(ego);
    const fallback=box(1.8,.7,4.3,0x91b8ff);fallback.position.y=.7;ego.add(fallback);
    const cabin=box(1.4,.55,1.8,0x23384d);cabin.position.set(0,1.25,-.2);ego.add(cabin);
    const brakeMaterial=new THREE.MeshStandardMaterial({color:0xff3737,emissive:0xff1515});
    materials.push(brakeMaterial);
    for(const x of [-.65,.65]){
      const g=new THREE.BoxGeometry(.35,.15,.08);geometries.push(g);
      const lamp=new THREE.Mesh(g,brakeMaterial);lamp.position.set(x,.75,2.15);ego.add(lamp);
    }
    const obstacle=box(1.9,1.3,4.5,0xf2b65d);obstacle.position.y=.75;scene.add(obstacle);
    let disposed=false;
    const imported:THREE.Object3D[]=[];
    new GLTFLoader().load('/models/car.glb',gltf=>{
      if(disposed){gltf.scene.traverse(o=>{if(o instanceof THREE.Mesh){o.geometry.dispose();const ms=Array.isArray(o.material)?o.material:[o.material];ms.forEach(m=>m.dispose())}});return;}
      const model=gltf.scene;
      // Kenney's front wheels lie on +Z. The road uses -Z as forward.
      // Rotate the asset before measuring its bounds so centering stays correct.
      model.rotation.y = Math.PI;
      model.updateMatrixWorld(true);
      const bounds=new THREE.Box3().setFromObject(model);
      const size=bounds.getSize(new THREE.Vector3());
      model.scale.setScalar(4.3/Math.max(size.x,size.z));
      const scaled=new THREE.Box3().setFromObject(model);
      const center=scaled.getCenter(new THREE.Vector3());
      model.position.set(-center.x,-scaled.min.y,-center.z);
      fallback.visible=cabin.visible=false;
      ego.add(model);imported.push(model);
    },undefined,()=>{/* The simple mesh remains usable if the asset cannot load. */});
    const resize=new ResizeObserver(()=>{
      const width=container.clientWidth,height=container.clientHeight;
      renderer.setSize(width,height);camera.aspect=width/Math.max(1,height);camera.updateProjectionMatrix();
    });resize.observe(container);
    let frame=0;
    function draw(){
      const s=latest.current;
      const x=s?.x_m??0, lateral=s?.y_m??0;
      // QNX x is road-forward, y is left. Three.js forward is negative z.
      ego.position.set(-lateral,0,0);ego.rotation.y=s?.heading_rad??0;
      ego.visible=Boolean(s);
      ground.position.x=-lateral;
      road.position.z=0;
      edges.forEach(m=>m.position.z=0);
      stripes.forEach((m,i)=>m.position.z=(i%30)*8-170+(x%8));
      posts.forEach((m,i)=>m.position.z=Math.floor(i/2)*12-170+(x%12));
      obstacle.visible=Boolean(s && s.distance_to_obstacle_m>=0 && s.distance_to_obstacle_m<110);
      if(s)obstacle.position.set(0,.75,-s.distance_to_obstacle_m-4.5);
      brakeMaterial.emissiveIntensity=s && (s.brake_active||s.measured_deceleration_mps2>.5)?3:.05;
      camera.position.set(-lateral+10,9,17);camera.lookAt(-lateral,0,-14);
      renderer.render(scene,camera);frame=requestAnimationFrame(draw);
    }draw();
    return ()=>{
      disposed=true;cancelAnimationFrame(frame);resize.disconnect();
      imported.forEach(model=>model.traverse(o=>{if(o instanceof THREE.Mesh){o.geometry.dispose();(Array.isArray(o.material)?o.material:[o.material]).forEach((m:THREE.Material)=>{for(const value of Object.values(m))if(value instanceof THREE.Texture)value.dispose();m.dispose()})}}));
      geometries.forEach(g=>g.dispose());materials.forEach(m=>m.dispose());renderer.dispose();renderer.domElement.remove();
    };
  },[]);
  return <div className="road-scene" ref={host} role="img" aria-label="3D chase view driven by QNX vehicle position and heading">
    <span className="scene-status">{error||(!state?'Waiting for QNX':stale?'Last measured pose':Math.abs(state.y_m)>5.25?'Outside road · measured pose':'Live QNX pose')}</span>
  </div>;
}
