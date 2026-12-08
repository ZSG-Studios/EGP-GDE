// Maintained opt-in fixture: project.godot -> physics_runtime.tscn -> PhysicsRuntime.
// Stage this directory under an owned .egp-data/tests copy with the qualified
// Box2D/Box3D addon payload and matching SDK11/editor. Build/import on dev-server;
// run with --headless --rendering-method dummy --rendering-driver dummy --verbose.
// Default: snapshot/RID regression; -- --softbody: unsupported-handle lifecycle.
// -- --invalid-rid is a separate expected-diagnostic probe, never a clean pass gate.
// Preserve native result markers and zero exit alongside strict lifecycle evidence.
using Godot;
using System;
public partial class PhysicsRuntime : Node {
 int checks;
 const double Dt=1.0/60;
 void Check(bool ok,string name){if(!ok)throw new Exception(name);checks++;GD.Print("NATIVE_CASE_PASS "+name);}
 public override void _Ready(){
  try{
   if(Array.Exists(OS.GetCmdlineUserArgs(),x=>x=="--softbody")){
    SoftBodyHandles();
    GD.Print($"SOFTBODY_LIFECYCLE_PASS checks={checks} unsupported_feature=1");GetTree().Quit(0);return;
   }
   if(Array.Exists(OS.GetCmdlineUserArgs(),x=>x=="--invalid-rid")){
    PhysicsServer3D.BodyAttachObjectInstanceId(default,1);PhysicsServer3D.FreeRid(default);
    GD.Print("INVALID_RID_DIAGNOSTICS_EXERCISED");GetTree().Quit(0);return;
   }
   TwoD();ThreeD();
   GD.Print($"NATIVE_PHYSICS_PASS checks={checks}");GetTree().Quit(0);
  }catch(Exception e){GD.PushError("NATIVE_PHYSICS_FAIL "+e);GetTree().Quit(1);}
 }
 void SoftBodyHandles(){
  bool attached=true,distinct=true;Rid last=default;
  for(int i=0;i<32;i++){
   var soft=new SoftBody3D();Rid rid=soft.GetPhysicsRid();
   attached&=rid.IsValid&&PhysicsServer3D.BodyGetObjectInstanceId(rid)==soft.GetInstanceId();
   distinct&=!last.IsValid||last!=rid;last=rid;soft.Free();
  }
  Check(attached,"unsupported SoftBody construction retains instance identity for 32 nodes");
  Check(distinct,"unsupported SoftBody free/recreate uses distinct RID generations");
  Rid token=PhysicsServer3D.SoftBodyCreate(),space=PhysicsServer3D.SpaceCreate();
  try{
   PhysicsServer3D.SpaceSetActive(space,false);
   Check(PhysicsServer3D.BodyGetObjectInstanceId(token)==0,"unsupported handle has no initial attached object");
   PhysicsServer3D.BodyAttachObjectInstanceId(token,GetInstanceId());
   Check(PhysicsServer3D.BodyGetObjectInstanceId(token)==GetInstanceId(),"unsupported handle attachment round trips");
   PhysicsServer3D.SoftBodySetSpace(token,space);
   Check(!PhysicsServer3D.SoftBodyGetSpace(token).IsValid,"unsupported handle does not acquire physics-space support");
  }finally{PhysicsServer3D.FreeRid(token);PhysicsServer3D.FreeRid(space);}
 }
 void TwoD(){
  var server=Engine.GetSingleton("Box2DPhysicsServer2D");
  Rid space=PhysicsServer2D.SpaceCreate(),other=PhysicsServer2D.SpaceCreate(),shape=PhysicsServer2D.CircleShapeCreate(),body=PhysicsServer2D.BodyCreate(),added=default;
  try{
   PhysicsServer2D.SpaceSetActive(space,false);PhysicsServer2D.SpaceSetActive(other,false);
   PhysicsServer2D.ShapeSetData(shape,0.5f);PhysicsServer2D.BodySetMode(body,PhysicsServer2D.BodyMode.Rigid);
   PhysicsServer2D.BodyAddShape(body,shape);PhysicsServer2D.BodySetSpace(body,space);
   PhysicsServer2D.BodyAttachObjectInstanceId(body,GetInstanceId());
   PhysicsServer2D.BodySetState(body,PhysicsServer2D.BodyState.Transform,new Transform2D(0,new Vector2(0,5)));
   PhysicsServer2D.BodySetState(body,PhysicsServer2D.BodyState.LinearVelocity,new Vector2(4,0));
   Check(PhysicsServer2D.BodyGetSpace(body)==space&&PhysicsServer2D.BodyGetObjectInstanceId(body)==GetInstanceId(),"2d valid body/RID attachment");
   server.Call("body_set_user_data",body,1234).Dispose();
   server.Call("space_step",space,Dt).Dispose();
   var before=PhysicsServer2D.BodyGetState(body,PhysicsServer2D.BodyState.Transform).AsTransform2D();
   var image=server.Call("space_snapshot",space).AsByteArray();Check(image.Length>0,"2d snapshot captures populated world");
   for(int i=0;i<12;i++)server.Call("space_step",space,Dt).Dispose();
   var target=PhysicsServer2D.BodyGetState(body,PhysicsServer2D.BodyState.Transform).AsTransform2D();
   Check(target.Origin.DistanceTo(before.Origin)>0.1f,"2d manual physics advances body");
   Check(!server.Call("space_restore",other,image).AsBool(),"2d rejects other-space checkpoint");
   Check(server.Call("space_restore",space,image).AsBool(),"2d restores live checkpoint");
   Check(PhysicsServer2D.BodyGetSpace(body)==space&&PhysicsServer2D.BodyGetState(body,PhysicsServer2D.BodyState.Transform).AsTransform2D().IsEqualApprox(before),"2d restore retains RID association and cached transform");
   Check(server.Call("body_get_user_data",body).AsInt32()==1234,"2d rollback preserves body user data");
   for(int i=0;i<12;i++)server.Call("space_step",space,Dt).Dispose();
   Check(PhysicsServer2D.BodyGetState(body,PhysicsServer2D.BodyState.Transform).AsTransform2D().IsEqualApprox(target),"2d deterministic replay");
   added=PhysicsServer2D.BodyCreate();PhysicsServer2D.BodySetMode(added,PhysicsServer2D.BodyMode.Rigid);PhysicsServer2D.BodyAddShape(added,shape);PhysicsServer2D.BodySetSpace(added,space);
   Check(!server.Call("space_restore",space,image).AsBool()&&PhysicsServer2D.BodyGetState(body,PhysicsServer2D.BodyState.Transform).AsTransform2D().IsEqualApprox(target),"2d rejects topology change without mutating live pose");
   PhysicsServer2D.FreeRid(added);added=default;
   var retired=body;PhysicsServer2D.FreeRid(body);body=default;body=PhysicsServer2D.BodyCreate();PhysicsServer2D.BodySetSpace(body,space);
   Check(body!=retired&&PhysicsServer2D.BodyGetSpace(body)==space,"2d freed/recreated RID generation is distinct");
  }finally{
   if(added.IsValid)PhysicsServer2D.FreeRid(added);if(body.IsValid)PhysicsServer2D.FreeRid(body);
   PhysicsServer2D.FreeRid(shape);PhysicsServer2D.FreeRid(other);PhysicsServer2D.FreeRid(space);
  }
 }
 void ThreeD(){
  var rigidProbe=new RigidBody3D();
  Check(rigidProbe.GetRid().IsValid,"3d engine rigid-body constructor returns a valid RID");
  rigidProbe.Free();
  var server=Engine.GetSingleton("Box3DPhysicsServer3D");
  Rid space=PhysicsServer3D.SpaceCreate(),other=PhysicsServer3D.SpaceCreate(),shape=PhysicsServer3D.SphereShapeCreate(),body=PhysicsServer3D.BodyCreate(),added=default;
  try{
   PhysicsServer3D.SpaceSetActive(space,false);PhysicsServer3D.SpaceSetActive(other,false);
   PhysicsServer3D.ShapeSetData(shape,0.5f);PhysicsServer3D.BodySetMode(body,PhysicsServer3D.BodyMode.Rigid);
   PhysicsServer3D.BodyAddShape(body,shape);PhysicsServer3D.BodySetSpace(body,space);PhysicsServer3D.BodyAttachObjectInstanceId(body,GetInstanceId());
   PhysicsServer3D.BodySetState(body,PhysicsServer3D.BodyState.Transform,new Transform3D(Basis.Identity,new Vector3(0,5,0)));
   PhysicsServer3D.BodySetState(body,PhysicsServer3D.BodyState.LinearVelocity,new Vector3(4,0,0));
   Check(PhysicsServer3D.BodyGetSpace(body)==space&&PhysicsServer3D.BodyGetObjectInstanceId(body)==GetInstanceId(),"3d valid body/RID attachment");
   server.Call("space_step",space,Dt).Dispose();var before=PhysicsServer3D.BodyGetState(body,PhysicsServer3D.BodyState.Transform).AsTransform3D();
   using var image=server.Call("space_snapshot",space);Check(image.AsGodotObject()!=null,"3d snapshot captures live world");
   for(int i=0;i<12;i++)server.Call("space_step",space,Dt).Dispose();
   var target=PhysicsServer3D.BodyGetState(body,PhysicsServer3D.BodyState.Transform).AsTransform3D();
   Check(target.Origin.DistanceTo(before.Origin)>0.1f,"3d manual physics advances body");
   Check(!server.Call("space_restore",other,image).AsBool(),"3d rejects other-space checkpoint");
   Check(server.Call("space_restore",space,image).AsBool(),"3d restores live checkpoint");
   Check(PhysicsServer3D.BodyGetSpace(body)==space&&PhysicsServer3D.BodyGetState(body,PhysicsServer3D.BodyState.Transform).AsTransform3D().IsEqualApprox(before),"3d rollback preserves RID and cached transform");
   for(int i=0;i<12;i++)server.Call("space_step",space,Dt).Dispose();
   Check(PhysicsServer3D.BodyGetState(body,PhysicsServer3D.BodyState.Transform).AsTransform3D().IsEqualApprox(target),"3d deterministic replay");
   added=PhysicsServer3D.BodyCreate();PhysicsServer3D.BodySetMode(added,PhysicsServer3D.BodyMode.Rigid);PhysicsServer3D.BodyAddShape(added,shape);PhysicsServer3D.BodySetSpace(added,space);
   Check(!server.Call("space_restore",space,image).AsBool()&&PhysicsServer3D.BodyGetState(body,PhysicsServer3D.BodyState.Transform).AsTransform3D().IsEqualApprox(target),"3d rejects topology change without mutating live pose");
   PhysicsServer3D.FreeRid(added);added=default;var retired=body;PhysicsServer3D.FreeRid(body);body=default;
   body=PhysicsServer3D.BodyCreate();PhysicsServer3D.BodySetSpace(body,space);
   Check(body!=retired&&PhysicsServer3D.BodyGetSpace(body)==space,"3d freed/recreated RID generation is distinct");
  }finally{
   if(added.IsValid)PhysicsServer3D.FreeRid(added);if(body.IsValid)PhysicsServer3D.FreeRid(body);
   PhysicsServer3D.FreeRid(shape);PhysicsServer3D.FreeRid(other);PhysicsServer3D.FreeRid(space);
  }
 }
}
