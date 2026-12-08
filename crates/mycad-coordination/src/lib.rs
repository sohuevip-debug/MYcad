//! Geometry analysis primitives ported from the NwcIO Compatibility design.
//! This crate operates on MYcad's shared ImportedModel mesh representation,
//! so RVM, NWD/NWC, RVT and future importers can use the same analysis pipeline.

use mycad_import_types::ImportedModel;
use std::cmp::Ordering;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vec3 { pub x: f64, pub y: f64, pub z: f64 }
impl Vec3 {
    pub const ZERO: Self = Self { x: 0.0, y: 0.0, z: 0.0 };
    pub fn new(x:f64,y:f64,z:f64)->Self { Self{x,y,z} }
    pub fn dot(self,b:Self)->f64 { self.x*b.x+self.y*b.y+self.z*b.z }
    pub fn cross(self,b:Self)->Self { Self::new(self.y*b.z-self.z*b.y,self.z*b.x-self.x*b.z,self.x*b.y-self.y*b.x) }
    pub fn length_squared(self)->f64 { self.dot(self) }
    pub fn length(self)->f64 { self.length_squared().sqrt() }
    pub fn normalized(self)->Self { let n=self.length(); if n>1e-15 && n.is_finite(){self/n}else{Self::ZERO} }
    pub fn finite(self)->bool { self.x.is_finite()&&self.y.is_finite()&&self.z.is_finite() }
    fn min(self,b:Self)->Self { Self::new(self.x.min(b.x),self.y.min(b.y),self.z.min(b.z)) }
    fn max(self,b:Self)->Self { Self::new(self.x.max(b.x),self.y.max(b.y),self.z.max(b.z)) }
    fn component(self,axis:usize)->f64 { match axis {0=>self.x,1=>self.y,_=>self.z} }
}
impl std::ops::Add for Vec3 { type Output=Self; fn add(self,b:Self)->Self{Self::new(self.x+b.x,self.y+b.y,self.z+b.z)} }
impl std::ops::Sub for Vec3 { type Output=Self; fn sub(self,b:Self)->Self{Self::new(self.x-b.x,self.y-b.y,self.z-b.z)} }
impl std::ops::Mul<f64> for Vec3 { type Output=Self; fn mul(self,s:f64)->Self{Self::new(self.x*s,self.y*s,self.z*s)} }
impl std::ops::Div<f64> for Vec3 { type Output=Self; fn div(self,s:f64)->Self{Self::new(self.x/s,self.y/s,self.z/s)} }

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aabb { pub min:Vec3, pub max:Vec3 }
impl Aabb {
    pub fn empty()->Self { Self{min:Vec3::new(f64::INFINITY,f64::INFINITY,f64::INFINITY),max:Vec3::new(f64::NEG_INFINITY,f64::NEG_INFINITY,f64::NEG_INFINITY)} }
    pub fn from_points(points:impl IntoIterator<Item=Vec3>)->Option<Self>{
        let mut b=Self::empty(); let mut any=false;
        for p in points { if !p.finite(){return None;} b.min=b.min.min(p); b.max=b.max.max(p); any=true; }
        any.then_some(b)
    }
    pub fn from_model(m:&ImportedModel)->Option<Self>{
        let b=Self{min:Vec3::new(m.bounds[0].x,m.bounds[0].y,m.bounds[0].z),max:Vec3::new(m.bounds[1].x,m.bounds[1].y,m.bounds[1].z)};
        b.valid().then_some(b)
    }
    pub fn valid(self)->bool { self.min.finite()&&self.max.finite()&&self.min.x<=self.max.x&&self.min.y<=self.max.y&&self.min.z<=self.max.z }
    pub fn center(self)->Vec3 { (self.min+self.max)*0.5 }
    pub fn union(self,b:Self)->Self { Self{min:self.min.min(b.min),max:self.max.max(b.max)} }
    pub fn intersects(self,b:Self)->bool { self.min.x<=b.max.x&&self.max.x>=b.min.x&&self.min.y<=b.max.y&&self.max.y>=b.min.y&&self.min.z<=b.max.z&&self.max.z>=b.min.z }
    pub fn contains(self,p:Vec3)->bool { p.x>=self.min.x&&p.x<=self.max.x&&p.y>=self.min.y&&p.y<=self.max.y&&p.z>=self.min.z&&p.z<=self.max.z }
    fn ray_entry(self,o:Vec3,d:Vec3,max:f64)->Option<f64>{
        let mut lo=0.0_f64; let mut hi=max;
        for axis in 0..3 {
            let origin=o.component(axis); let dir=d.component(axis);
            let mn=self.min.component(axis); let mx=self.max.component(axis);
            if dir.abs()<1e-15 { if origin<mn||origin>mx{return None;} }
            else { let inv=1.0/dir; let mut a=(mn-origin)*inv; let mut b=(mx-origin)*inv; if a>b{std::mem::swap(&mut a,&mut b);} lo=lo.max(a); hi=hi.min(b); if hi<lo{return None;} }
        }
        Some(lo)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Ray { pub origin:Vec3, pub direction:Vec3 }
impl Ray { pub fn new(origin:Vec3,direction:Vec3)->Option<Self>{let d=direction.normalized(); (origin.finite()&&d.length_squared()>0.0).then_some(Self{origin,direction:d})} }

#[derive(Clone, Debug, PartialEq)]
pub struct RaycastHit { pub model_index:usize, pub triangle_index:usize, pub distance:f64, pub point:Vec3, pub normal:Vec3 }

#[derive(Clone, Debug)]
struct Entry { model_index:usize, bounds:Aabb, centroid:Vec3 }
#[derive(Clone, Debug)]
struct BvhNode { bounds:Aabb, left:Option<usize>, right:Option<usize>, start:usize, end:usize }
impl BvhNode { fn leaf(&self)->bool { self.left.is_none()&&self.right.is_none() } }

/// SAH-inspired median BVH; leaves contain at most four model meshes.
pub struct SpatialIndex<'a> { models:&'a [ImportedModel], entries:Vec<Entry>, order:Vec<usize>, nodes:Vec<BvhNode>, root:Option<usize> }
impl<'a> SpatialIndex<'a> {
    pub fn build(models:&'a [ImportedModel])->Self {
        let entries:Vec<Entry>=models.iter().enumerate().filter_map(|(i,m)|{
            let bounds=Aabb::from_model(m).or_else(||Aabb::from_points(m.mesh.vertices.iter().map(|p|Vec3::new(p.x,p.y,p.z))))?;
            Some(Entry{model_index:i,centroid:bounds.center(),bounds})
        }).collect();
        let mut index=Self{models,order:(0..entries.len()).collect(),entries,nodes:Vec::new(),root:None};
        if !index.order.is_empty(){let root=index.build_node(0,index.order.len());index.root=Some(root);}
        index
    }
    fn build_node(&mut self,start:usize,end:usize)->usize {
        let mut bounds=self.entries[self.order[start]].bounds;
        let mut cmin=self.entries[self.order[start]].centroid; let mut cmax=cmin;
        for i in start+1..end {let e=&self.entries[self.order[i]];bounds=bounds.union(e.bounds);cmin=cmin.min(e.centroid);cmax=cmax.max(e.centroid);}
        let id=self.nodes.len(); self.nodes.push(BvhNode{bounds,left:None,right:None,start,end});
        if end-start>4 {
            let extent=cmax-cmin;
            let axis=if extent.x>=extent.y&&extent.x>=extent.z{0}else if extent.y>=extent.z{1}else{2};
            self.order[start..end].sort_by(|a,b|self.entries[*a].centroid.component(axis).partial_cmp(&self.entries[*b].centroid.component(axis)).unwrap_or(Ordering::Equal));
            let mid=start+(end-start)/2;
            let left=self.build_node(start,mid); let right=self.build_node(mid,end);
            self.nodes[id].left=Some(left);self.nodes[id].right=Some(right);
        }
        id
    }
    pub fn mesh_count(&self)->usize { self.entries.len() }
    pub fn query_aabb(&self,query:Aabb)->Vec<usize>{
        let mut out=Vec::new();let Some(root)=self.root else{return out};let mut stack=vec![root];
        while let Some(id)=stack.pop(){let n=&self.nodes[id];if !n.bounds.intersects(query){continue;}
            if n.leaf(){for k in n.start..n.end{let e=&self.entries[self.order[k]];if e.bounds.intersects(query){out.push(e.model_index);}}}
            else{if let Some(l)=n.left{stack.push(l);}if let Some(r)=n.right{stack.push(r);}}
        }
        out.sort_unstable();out.dedup();out
    }
    pub fn raycast(&self,ray:Ray,max_distance:f64)->Option<RaycastHit>{
        let root=self.root?;let mut best=max_distance;let mut hit=None;let mut stack=vec![root];
        while let Some(id)=stack.pop(){let n=&self.nodes[id];if n.bounds.ray_entry(ray.origin,ray.direction,best).is_none(){continue;}
            if n.leaf(){for k in n.start..n.end{let e=&self.entries[self.order[k]];if let Some(m)=self.models.get(e.model_index){raycast_model(m,e.model_index,ray,&mut best,&mut hit);}}}
            else{if let Some(l)=n.left{stack.push(l);}if let Some(r)=n.right{stack.push(r);}}
        } hit
    }
    pub fn raycast_all(&self,ray:Ray,max_distance:f64)->Vec<RaycastHit>{
        let mut hits=Vec::new();let Some(root)=self.root else{return hits};let mut stack=vec![root];
        while let Some(id)=stack.pop(){let n=&self.nodes[id];if n.bounds.ray_entry(ray.origin,ray.direction,max_distance).is_none(){continue;}
            if n.leaf(){for k in n.start..n.end{let e=&self.entries[self.order[k]];if let Some(m)=self.models.get(e.model_index){collect_model_hits(m,e.model_index,ray,max_distance,&mut hits);}}}
            else{if let Some(l)=n.left{stack.push(l);}if let Some(r)=n.right{stack.push(r);}}
        }
        hits.sort_by(|a,b|a.distance.partial_cmp(&b.distance).unwrap_or(Ordering::Equal));hits
    }
}

fn vertex(m:&ImportedModel,i:usize)->Option<Vec3>{let p=*m.mesh.vertices.get(i)?;Some(Vec3::new(p.x,p.y,p.z))}
fn triangle_hit(ray:Ray,a:Vec3,b:Vec3,c:Vec3)->Option<(f64,Vec3)>{
    let e1=b-a;let e2=c-a;let h=ray.direction.cross(e2);let det=e1.dot(h);
    if det.abs()<1e-12{return None;}let inv=1.0/det;let s=ray.origin-a;let u=inv*s.dot(h);if !(0.0..=1.0).contains(&u){return None;}
    let q=s.cross(e1);let v=inv*ray.direction.dot(q);if v<0.0||u+v>1.0{return None;}
    let t=inv*e2.dot(q);if t<=1e-8||!t.is_finite(){return None;}
    Some((t,e1.cross(e2).normalized()))
}
fn raycast_model(m:&ImportedModel,mi:usize,ray:Ray,best:&mut f64,hit:&mut Option<RaycastHit>){
    let idx=&m.mesh.indices;for (ti,t) in idx.chunks_exact(3).enumerate(){let (Some(a),Some(b),Some(c))=(vertex(m,t[0]),vertex(m,t[1]),vertex(m,t[2]))else{continue;};
        if let Some((d,n))=triangle_hit(ray,a,b,c){if d<*best{*best=d;*hit=Some(RaycastHit{model_index:mi,triangle_index:ti,distance:d,point:ray.origin+ray.direction*d,normal:n});}}
    }
}
fn collect_model_hits(m:&ImportedModel,mi:usize,ray:Ray,max:f64,out:&mut Vec<RaycastHit>){
    for (ti,t) in m.mesh.indices.chunks_exact(3).enumerate(){let (Some(a),Some(b),Some(c))=(vertex(m,t[0]),vertex(m,t[1]),vertex(m,t[2]))else{continue;};
        if let Some((d,n))=triangle_hit(ray,a,b,c){if d<=max{out.push(RaycastHit{model_index:mi,triangle_index:ti,distance:d,point:ray.origin+ray.direction*d,normal:n});}}
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DistanceMeasurement { pub distance:f64,pub delta:Vec3,pub horizontal:f64,pub vertical:f64,pub pitch_degrees:f64,pub azimuth_degrees:f64 }
pub fn measure_distance(a:Vec3,b:Vec3)->DistanceMeasurement{
    let d=b-a;let distance=d.length();let horizontal=(d.x*d.x+d.y*d.y).sqrt();
    let pitch=if distance>1e-12{(d.z/distance).clamp(-1.0,1.0).asin().to_degrees()}else{0.0};
    let mut azimuth=if horizontal>1e-12{d.y.atan2(d.x).to_degrees()}else{0.0};if azimuth<0.0{azimuth+=360.0;}
    DistanceMeasurement{distance,delta:d,horizontal,vertical:d.z.abs(),pitch_degrees:pitch,azimuth_degrees:azimuth}
}
pub fn measure_path(points:&[Vec3])->(Vec<f64>,f64){let mut segments=Vec::with_capacity(points.len().saturating_sub(1));let mut total=0.0;for w in points.windows(2){let d=(w[1]-w[0]).length();segments.push(d);total+=d;}(segments,total)}
pub fn triangle_area(a:Vec3,b:Vec3,c:Vec3)->f64{(b-a).cross(c-a).length()*0.5}
pub fn closest_point_on_triangle(p:Vec3,a:Vec3,b:Vec3,c:Vec3)->Vec3{
    let ab=b-a;let ac=c-a;let ap=p-a;let d1=ab.dot(ap);let d2=ac.dot(ap);if d1<=0.0&&d2<=0.0{return a;}
    let bp=p-b;let d3=ab.dot(bp);let d4=ac.dot(bp);if d3>=0.0&&d4<=d3{return b;}
    let vc=d1*d4-d3*d2;if vc<=0.0&&d1>=0.0&&d3<=0.0{return a+ab*(d1/(d1-d3));}
    let cp=p-c;let d5=ab.dot(cp);let d6=ac.dot(cp);if d6>=0.0&&d5<=d6{return c;}
    let vb=d5*d2-d1*d6;if vb<=0.0&&d2>=0.0&&d6<=0.0{return a+ac*(d2/(d2-d6));}
    let va=d3*d6-d5*d4;if va<=0.0&&(d4-d3)>=0.0&&(d5-d6)>=0.0{return b+(c-b)*((d4-d3)/((d4-d3)+(d5-d6)));}
    let denom=1.0/(va+vb+vc);a+ab*(vb*denom)+ac*(vc*denom)
}
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct PointMeshMeasurement { pub closest_point:Vec3,pub distance:f64,pub triangle_index:usize,pub normal:Vec3 }
pub fn measure_point_to_mesh(point:Vec3,model:&ImportedModel)->Option<PointMeshMeasurement>{
    let mut best=f64::INFINITY;let mut result=None;
    for (ti,t) in model.mesh.indices.chunks_exact(3).enumerate(){let (Some(a),Some(b),Some(c))=(vertex(model,t[0]),vertex(model,t[1]),vertex(model,t[2]))else{continue;};
        let q=closest_point_on_triangle(point,a,b,c);let d=(q-point).length();if d<best{best=d;result=Some(PointMeshMeasurement{closest_point:q,distance:d,triangle_index:ti,normal:(b-a).cross(c-a).normalized()});}}
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test] fn distance_has_horizontal_vertical_and_angles(){let r=measure_distance(Vec3::ZERO,Vec3::new(3.0,4.0,12.0));assert!((r.distance-13.0).abs()<1e-10);assert!((r.horizontal-5.0).abs()<1e-10);assert!((r.vertical-12.0).abs()<1e-10);}
    #[test] fn closest_point_clamps_to_triangle_vertex(){let q=closest_point_on_triangle(Vec3::new(-1.0,-1.0,0.0),Vec3::ZERO,Vec3::new(1.0,0.0,0.0),Vec3::new(0.0,1.0,0.0));assert_eq!(q,Vec3::ZERO);}
    #[test] fn aabb_ray_handles_parallel_axes(){let b=Aabb{min:Vec3::ZERO,max:Vec3::new(1.0,1.0,1.0)};assert!(b.ray_entry(Vec3::new(-1.0,0.5,0.5),Vec3::new(1.0,0.0,0.0),100.0).is_some());assert!(b.ray_entry(Vec3::new(-1.0,2.0,0.5),Vec3::new(1.0,0.0,0.0),100.0).is_none());}
}
