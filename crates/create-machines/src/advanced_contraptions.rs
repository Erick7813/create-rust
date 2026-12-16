//! Host-independent planners and transfer contracts for complete contraptions.
use std::collections::{BTreeMap, BTreeSet};
use crate::kinetics::{Axis, Pos};
use crate::kinetics::contraption::{PlannedBlock, Transform};

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BlockEntitySnapshot { pub position: Pos, pub type_id: String, pub payload: Vec<u8> }
#[derive(Clone, Debug, PartialEq)]
pub struct EntitySnapshot {
    pub id: String, pub type_id: String, pub payload: Vec<u8>,
    pub position: [f64;3], pub velocity: [f64;3], pub yaw: f32, pub pitch: f32,
}
#[derive(Clone, Debug, PartialEq)]
pub struct PlannedEntity { pub before: EntitySnapshot, pub after: EntitySnapshot }
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PlannedBlockEntity { pub source: Pos, pub destination: Pos, pub snapshot: BlockEntitySnapshot }
#[derive(Clone, Debug, PartialEq)]
pub struct FullTransferPlan { pub blocks: Vec<PlannedBlock>, pub block_entities: Vec<PlannedBlockEntity>, pub entities: Vec<PlannedEntity> }

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FullPlanError { DuplicateBlockEntity, DuplicateEntity, MissingBlockEntitySnapshot, BlockEntityOutsideStructure, InvalidEntityTransform, PayloadTooLarge }

pub fn rotate_vec3(v: [f64;3], axis: Axis, radians: f64) -> Option<[f64;3]> {
    if !radians.is_finite() || v.iter().any(|x| !x.is_finite()) { return None; }
    let (s,c)=radians.sin_cos();
    Some(match axis {
        Axis::X => [v[0],v[1]*c-v[2]*s,v[1]*s+v[2]*c],
        Axis::Y => [v[0]*c+v[2]*s,v[1],-v[0]*s+v[2]*c],
        Axis::Z => [v[0]*c-v[1]*s,v[0]*s+v[1]*c,v[2]],
    })
}
pub fn transform_entity(e:&EntitySnapshot,t:Transform,radians:f64)->Option<EntitySnapshot>{
    let p=t.pivot.map(f64::from);
    let rel=[e.position[0]-p[0],e.position[1]-p[1],e.position[2]-p[2]];
    let v=rotate_vec3(rel,t.axis,radians)?;
    let velocity=rotate_vec3(e.velocity,t.axis,radians)?;
    let mut out=e.clone();
    out.position=[p[0]+v[0]+f64::from(t.translation[0]),p[1]+v[1]+f64::from(t.translation[1]),p[2]+v[2]+f64::from(t.translation[2])];
    out.velocity=velocity;
    if !out.yaw.is_finite()||!out.pitch.is_finite(){return None;}
    if t.axis==Axis::Y { out.yaw=(out.yaw-radians.to_degrees() as f32).rem_euclid(360.0); }
    Some(out)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContinuousMotion { pub pivot:[f64;3], pub axis:Axis, pub start_angle:f64, pub angular_velocity:f64, pub started_at:f64, pub duration:f64 }
impl ContinuousMotion {
    pub fn angle_at(self,now:f64)->Option<f64>{
        if !now.is_finite()||!self.start_angle.is_finite()||!self.angular_velocity.is_finite()||!self.started_at.is_finite()||!self.duration.is_finite()||self.duration<=0.0{return None;}
        Some(self.start_angle+self.angular_velocity*(now-self.started_at).clamp(0.0,self.duration))
    }
    pub fn finished(self,now:f64)->bool{now.is_finite()&&now>=self.started_at+self.duration}
    pub fn pose(self,point:[f64;3],now:f64)->Option<[f64;3]>{
        let a=self.angle_at(now)?;let r=[point[0]-self.pivot[0],point[1]-self.pivot[1],point[2]-self.pivot[2]];
        let v=rotate_vec3(r,self.axis,a)?;Some([self.pivot[0]+v[0],self.pivot[1]+v[1],self.pivot[2]+v[2]])
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Attachment { pub a:Pos, pub b:Pos }
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AssemblyRules { pub max_blocks:usize, pub anchored:BTreeSet<Pos>, pub attachments:BTreeSet<Attachment>, pub movable:BTreeSet<Pos> }
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum AssemblyError { Empty, TooLarge, Anchored, Unmovable{position:Pos} }
pub fn assemble_connected(seed:Pos,rules:&AssemblyRules)->Result<Vec<Pos>,AssemblyError>{
    if rules.max_blocks==0||!rules.movable.contains(&seed){return Err(AssemblyError::Empty);}
    let mut adj:BTreeMap<Pos,Vec<Pos>>=BTreeMap::new();
    for e in &rules.attachments{adj.entry(e.a).or_default().push(e.b);adj.entry(e.b).or_default().push(e.a);}
    let mut seen=BTreeSet::new();let mut q=std::collections::VecDeque::from([seed]);
    while let Some(p)=q.pop_front(){if !seen.insert(p){continue;}
        if rules.anchored.contains(&p){return Err(AssemblyError::Anchored);}
        if !rules.movable.contains(&p){return Err(AssemblyError::Unmovable{position:p});}
        if seen.len()>rules.max_blocks{return Err(AssemblyError::TooLarge);}
        if let Some(ns)=adj.get(&p){q.extend(ns.iter().copied());}
    }
    Ok(seen.into_iter().collect())
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PistonAction { Extend, Retract }
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PistonPlan { pub action:PistonAction, pub direction:Pos, pub moved:Vec<(Pos,Pos)> }
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PistonError { InvalidDirection, TooManyBlocks, Immovable{position:Pos}, CoordinateOverflow, DuplicatePosition }
pub fn plan_piston(line:&[Pos],direction:Pos,action:PistonAction,max_push:usize,movable:impl Fn(Pos)->bool)->Result<PistonPlan,PistonError>{
    if direction.iter().map(|v|v.abs()).sum::<i32>()!=1{return Err(PistonError::InvalidDirection);}
    if line.len()>max_push{return Err(PistonError::TooManyBlocks);}
    let mut seen=BTreeSet::new();let mut moved=Vec::with_capacity(line.len());
    for &src in line{
        if !seen.insert(src){return Err(PistonError::DuplicatePosition);}
        if !movable(src){return Err(PistonError::Immovable{position:src});}
        let sign=if action==PistonAction::Extend{1}else{-1};
        let dst=[src[0].checked_add(direction[0]*sign).ok_or(PistonError::CoordinateOverflow)?,src[1].checked_add(direction[1]*sign).ok_or(PistonError::CoordinateOverflow)?,src[2].checked_add(direction[2]*sign).ok_or(PistonError::CoordinateOverflow)?];
        moved.push((src,dst));
    }
    if action==PistonAction::Extend{moved.reverse();}
    Ok(PistonPlan{action,direction,moved})
}

/// The host serialization must include every inventory slot, component, fluid and machine field.
pub trait FullContraptionWorld: super::contraptions::BlockWorld {
    fn get_block_entity(&self,p:Pos)->Result<Option<BlockEntitySnapshot>,String>;
    fn set_block_entity(&mut self,p:Pos,v:Option<&BlockEntitySnapshot>)->Result<(),String>;
    fn get_entity(&self,id:&str)->Result<Option<EntitySnapshot>,String>;
    fn set_entity(&mut self,id:&str,v:&EntitySnapshot)->Result<(),String>;
}
#[derive(Clone,Debug,PartialEq,Eq)]
pub enum FullCommitError {
    InvalidPlan(FullPlanError), ReadFailed{position:Pos,reason:String},
    BlockEntityWriteFailed{position:Pos,reason:String}, EntityWriteFailed{id:String,reason:String},
    BlockCommit(String), RollbackIncomplete{failures:Vec<String>},
}
pub fn validate_full_plan(plan:&FullTransferPlan)->Result<(),FullPlanError>{
    let mut src=BTreeSet::new();let mut dst=BTreeSet::new();
    for be in &plan.block_entities{
        if be.snapshot.payload.len()>1_048_576{return Err(FullPlanError::PayloadTooLarge);}
        if !src.insert(be.source)||!dst.insert(be.destination){return Err(FullPlanError::DuplicateBlockEntity);}
        if be.snapshot.position!=be.source{return Err(FullPlanError::MissingBlockEntitySnapshot);}
        if !plan.blocks.iter().any(|b|b.source==be.source){return Err(FullPlanError::BlockEntityOutsideStructure);}
    }
    let mut ids=BTreeSet::new();
    for e in &plan.entities{
        if !ids.insert(e.before.id.clone())||e.before.id!=e.after.id{return Err(FullPlanError::DuplicateEntity);}
        if e.before.payload.len()>1_048_576||e.after.payload.len()>1_048_576{return Err(FullPlanError::PayloadTooLarge);}
        if e.after.position.iter().chain(e.after.velocity.iter()).any(|v|!v.is_finite())||!e.after.yaw.is_finite()||!e.after.pitch.is_finite(){return Err(FullPlanError::InvalidEntityTransform);}
    }
    Ok(())
}

/// Transactional host adapter entry point. Caller must hold the server mutation lock.
pub fn commit_full(world:&mut impl FullContraptionWorld,plan:&FullTransferPlan,air:u32)->Result<(),FullCommitError>{
    validate_full_plan(plan).map_err(FullCommitError::InvalidPlan)?;
    let mut states=BTreeMap::new();
    let mut bes=BTreeMap::new();
    for b in &plan.blocks{for p in [b.source,b.destination]{if !states.contains_key(&p){states.insert(p,world.get_block(p).map_err(|reason|FullCommitError::ReadFailed{position:p,reason})?);}}}
    for be in &plan.block_entities{for p in [be.source,be.destination]{if !bes.contains_key(&p){bes.insert(p,world.get_block_entity(p).map_err(|reason|FullCommitError::ReadFailed{position:p,reason})?);}}}
    for be in &plan.block_entities{
        if bes[&be.source].as_ref()!=Some(&be.snapshot){return Err(FullCommitError::ReadFailed{position:be.source,reason:"block entity changed since capture".into()});}
        if be.source!=be.destination&&bes[&be.destination].is_some()&&!plan.block_entities.iter().any(|x|x.source==be.destination){return Err(FullCommitError::ReadFailed{position:be.destination,reason:"destination block entity occupied".into()});}
    }
    let mut entities=BTreeMap::new();
    for e in &plan.entities{
        let got=world.get_entity(&e.before.id).map_err(|reason|FullCommitError::EntityWriteFailed{id:e.before.id.clone(),reason})?;
        if got.as_ref()!=Some(&e.before){return Err(FullCommitError::EntityWriteFailed{id:e.before.id.clone(),reason:"entity changed since capture".into()});}
        entities.insert(e.before.id.clone(),e.before.clone());
    }
    super::contraptions::commit(world,&plan.blocks,air).map_err(|e|FullCommitError::BlockCommit(format!("{e:?}")))?;
    let mut failure=None;
    // Clear every source before restoring any destination, so swaps and
    // overlapping contraptions cannot overwrite another source payload.
    for be in &plan.block_entities{
        if let Err(reason)=world.set_block_entity(be.source,None){
            failure=Some(FullCommitError::BlockEntityWriteFailed{position:be.source,reason});break;
        }
    }
    if failure.is_none(){
        for be in &plan.block_entities{
            let moved=BlockEntitySnapshot{position:be.destination,..be.snapshot.clone()};
            if let Err(reason)=world.set_block_entity(be.destination,Some(&moved)){
                failure=Some(FullCommitError::BlockEntityWriteFailed{position:be.destination,reason});break;
            }
        }
    }
    if failure.is_none(){for e in &plan.entities{if let Err(reason)=world.set_entity(&e.after.id,&e.after){failure=Some(FullCommitError::EntityWriteFailed{id:e.after.id.clone(),reason});break;}}}
    if let Some(error)=failure{
        let mut rollback=Vec::new();
        for (p,v) in &bes{if let Err(e)=world.set_block_entity(*p,v.as_ref()){rollback.push(format!("block entity {p:?}: {e}"));}}
        for (id,v) in &entities{if let Err(e)=world.set_entity(id,v){rollback.push(format!("entity {id}: {e}"));}}
        for (p,v) in &states{if let Err(e)=world.set_block(*p,*v){rollback.push(format!("block {p:?}: {e}"));}}
        if rollback.is_empty(){return Err(error);}
        return Err(FullCommitError::RollbackIncomplete{failures:rollback});
    }
    Ok(())
}

#[cfg(test)]
mod tests{
 use super::*;
 #[test]fn continuous_motion_interpolates(){let m=ContinuousMotion{pivot:[0.,0.,0.],axis:Axis::Y,start_angle:0.,angular_velocity:std::f64::consts::FRAC_PI_2,started_at:10.,duration:1.};assert!((m.angle_at(10.5).unwrap()-std::f64::consts::FRAC_PI_4).abs()<1e-9);assert!(m.finished(11.));let p=m.pose([1.,0.,0.],11.).unwrap();assert!(p[0].abs()<1e-9&&(p[2]+1.).abs()<1e-9);}
 #[test]fn assembly_obeys_glue_and_anchors(){let a=[0,0,0];let b=[1,0,0];let c=[2,0,0];let r=AssemblyRules{max_blocks:8,anchored:BTreeSet::new(),attachments:BTreeSet::from([Attachment{a,b},Attachment{a:b,b:c}]),movable:BTreeSet::from([a,b,c])};assert_eq!(assemble_connected(a,&r).unwrap(),vec![a,b,c]);let mut x=r.clone();x.anchored.insert(b);assert_eq!(assemble_connected(a,&x),Err(AssemblyError::Anchored));}
 #[test]fn piston_push_order_and_limits(){let line=vec![[1,0,0],[2,0,0],[3,0,0]];let p=plan_piston(&line,[1,0,0],PistonAction::Extend,12,|_|true).unwrap();assert_eq!(p.moved[0],([3,0,0],[4,0,0]));assert!(matches!(plan_piston(&line,[1,0,0],PistonAction::Extend,12,|p|p!=[2,0,0]),Err(PistonError::Immovable{..})));}
 #[test]fn entity_transform_moves_position_and_velocity(){let e=EntitySnapshot{id:"e".into(),type_id:"minecraft:item".into(),payload:vec![],position:[1.,0.,0.],velocity:[1.,0.,0.],yaw:0.,pitch:0.};let t=Transform{pivot:[0,0,0],translation:[0,0,0],axis:Axis::Y,quarter_turns:1};let r=transform_entity(&e,t,std::f64::consts::FRAC_PI_2).unwrap();assert!((r.position[2]+1.).abs()<1e-9&&(r.velocity[2]+1.).abs()<1e-9);}
}
