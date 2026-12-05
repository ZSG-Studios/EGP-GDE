#!/usr/bin/env python3
"""Generates the Godot-facing Box3DNative class from the declarations in src/native/box3d_native_core.h.

The core (namespace b3n) is plain C++ over the Box3D C API; this script emits one thin bound method per core
function, converting Variants with the helpers in box3d_native_convert.h. Re-run after editing the core:

    tools\\python\\python\\python.exe tools\\gen_native_bindings.py

Functions the type rules below cannot express are listed as "hand-written" and live at the end of the generated
files' companion section in box3d_native_manual.cpp.
"""

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CORE = ROOT / "src/native/box3d_native_core.h"
OUT_H = ROOT / "src/native/box3d_native.gen.h"
OUT_CPP = ROOT / "src/native/box3d_native.gen.cpp"

# Functions bound by hand (out-pointers, in/out vectors, registry plumbing). Mirrored in box3d_native_manual.cpp.
HAND_WRITTEN = {
    "register_hull_owned", "register_box_hull_owned", "register_hull_borrowed", "resolve_hull", "destroy_hull_handle",
    "register_mesh_owned", "register_mesh_borrowed", "resolve_mesh", "destroy_mesh_handle",
    "register_height_field_owned", "register_height_field_borrowed", "resolve_height_field", "destroy_height_field_handle",
    "register_compound_owned", "register_compound_from_bytes", "register_compound_borrowed", "resolve_compound", "destroy_compound_handle",
    "register_recording_owned", "resolve_recording", "destroy_recording_handle", "cleanup_all_handles",
    "get_compound_capsule", "get_compound_sphere",
    "world_dump_memory_stats", "world_dump_shape_bounds", "compute_cos_sin", "shape_get_mesh",
}

# Parameter types that come in as a Dictionary and are converted with a dict_to_* helper.
# name: (godot type, expression template using {n} for the argument, locals needed before the call)
DICT_PARAMS = {
    "b3Capacity": ("b3n_gd::dict_to_capacity({n})", []),
    "b3WorldDef": ("b3n_gd::dict_to_world_def({n})", []),
    "b3BodyDef": ("b3n_gd::dict_to_body_def({n}, {name_storage})", ["std::string {name_storage}"]),
    "b3Filter": ("b3n_gd::dict_to_filter({n})", []),
    "b3QueryFilter": ("b3n_gd::dict_to_query_filter({n}, {name_storage})", ["std::string {name_storage}"]),
    "b3SurfaceMaterial": ("b3n_gd::dict_to_surface_material({n})", []),
    "b3ShapeDef": ("b3n_gd::dict_to_shape_def({n}, {name_storage}, {mats_storage})", ["std::string {name_storage}", "std::vector<b3SurfaceMaterial> {mats_storage}"]),
    "b3ExplosionDef": ("b3n_gd::dict_to_explosion_def({n})", []),
    "b3DebugDraw": ("b3n_gd::dict_to_debug_draw({n})", []),
    "b3MassData": ("b3n_gd::dict_to_mass_data({n})", []),
    "b3Sphere": ("b3n_gd::dict_to_sphere({n})", []),
    "b3Capsule": ("b3n_gd::dict_to_capsule({n})", []),
    "b3Sweep": ("b3n_gd::dict_to_sweep({n})", []),
    "b3CollisionPlane": ("b3n_gd::dict_to_collision_plane({n})", []),
    "b3BoxHull": ("b3n_gd::dict_to_box_hull({n})", []),
    "b3RayCastInput": ("b3n_gd::dict_to_ray_cast_input({n})", []),
    "CompoundDefInput": ("b3n_gd::dict_to_compound_def({n})", []),
    "b3ParallelJointDef": ("b3n_gd::dict_to_parallel_joint_def({n})", []),
    "b3MotionLockJointDef": ("b3n_gd::dict_to_motion_lock_joint_def({n})", []),
    "b3DistanceJointDef": ("b3n_gd::dict_to_distance_joint_def({n})", []),
    "b3MotorJointDef": ("b3n_gd::dict_to_motor_joint_def({n})", []),
    "b3MoverJointDef": ("b3n_gd::dict_to_mover_joint_def({n})", []),
    "b3PogoJointDef": ("b3n_gd::dict_to_pogo_joint_def({n})", []),
    "b3FilterJointDef": ("b3n_gd::dict_to_filter_joint_def({n})", []),
    "b3PrismaticJointDef": ("b3n_gd::dict_to_prismatic_joint_def({n})", []),
    "b3RevoluteJointDef": ("b3n_gd::dict_to_revolute_joint_def({n})", []),
    "b3SphericalJointDef": ("b3n_gd::dict_to_spherical_joint_def({n})", []),
    "b3TireJointDef": ("b3n_gd::dict_to_tire_joint_def({n})", []),
    "b3WeldJointDef": ("b3n_gd::dict_to_weld_joint_def({n})", []),
    "b3WheelJointDef": ("b3n_gd::dict_to_wheel_joint_def({n})", []),
}

# Scalar / geometric parameter types: godot type -> expression converting the Variant argument.
VALUE_PARAMS = {
    "bool": "bool", "int": "int", "int32_t": "int32_t", "int64_t": "int64_t", "uint32_t": "int64_t", "uint64_t": "int64_t", "size_t": "int64_t",
    "float": "float", "std::string": "String",
    "b3Vec3": "Vector3", "b3Pos": "Vector3", "b3Vec2": "Vector2", "b3Quat": "Quaternion", "b3Transform": "Transform3D",
    "b3WorldTransform": "Transform3D", "b3AABB": "AABB", "b3Matrix3": "Basis", "b3Plane": "Plane",
}
VALUE_EXPR = {
    "uint32_t": "(uint32_t){n}", "uint64_t": "(uint64_t){n}", "size_t": "(size_t){n}",
    "std::string": "std::string(({n}).utf8().get_data())",
    "b3Vec3": "to_box3d({n})", "b3Pos": "to_box3d_pos({n})", "b3Vec2": "b3n_gd::gd_to_vec2({n})", "b3Quat": "to_box3d({n})",
    "b3Transform": "to_box3d({n})", "b3WorldTransform": "to_box3d_world({n})", "b3AABB": "to_box3d({n})", "b3Matrix3": "to_box3d({n})",
    "b3Plane": "b3n_gd::gd_to_plane({n})",
}
# Vector parameter element types: godot packed type -> expression.
VECTOR_PARAMS = {
    "b3Vec3": ("PackedVector3Array", "b3n_gd::gd_to_vec3_list({n})"),
    "int64_t": ("PackedInt64Array", "b3n_gd::gd_to_int64_list({n})"),
    "int32_t": ("PackedInt32Array", "b3n_gd::gd_to_int32_list({n})"),
    "int": ("PackedInt32Array", "b3n_gd::gd_to_int32_list({n})"),
    "float": ("PackedFloat32Array", "b3n_gd::gd_to_float_list({n})"),
    "uint8_t": ("PackedByteArray", "b3n_gd::gd_to_byte_list({n})"),
}
# Return types: godot type -> expression converting the core result {r}.
RETURNS = {
    "void": ("void", None), "bool": ("bool", "{r}"), "int": ("int", "(int)({r})"), "int32_t": ("int32_t", "{r}"), "int64_t": ("int64_t", "{r}"),
    "uint32_t": ("int64_t", "(int64_t)({r})"), "uint64_t": ("int64_t", "(int64_t)({r})"), "size_t": ("int64_t", "(int64_t)({r})"), "float": ("float", "{r}"),
    "std::string": ("String", "String::utf8(({r}).c_str())"),
    "b3Vec3": ("Vector3", "to_godot({r})"), "b3Pos": ("Vector3", "to_godot_pos({r})"), "b3Vec2": ("Vector2", "b3n_gd::vec2_to_gd({r})"),
    "b3Quat": ("Quaternion", "to_godot({r})"), "b3Transform": ("Transform3D", "to_godot({r})"), "b3WorldTransform": ("Transform3D", "to_godot_world({r})"),
    "b3AABB": ("AABB", "to_godot({r})"), "b3Matrix3": ("Basis", "to_godot({r})"),
    "b3Version": ("Dictionary", "b3n_gd::version_to_dict({r})"), "b3Capacity": ("Dictionary", "b3n_gd::capacity_to_dict({r})"),
    "b3Profile": ("Dictionary", "b3n_gd::profile_to_dict({r})"), "b3Counters": ("Dictionary", "b3n_gd::counters_to_dict({r})"),
    "b3MassData": ("Dictionary", "b3n_gd::mass_data_to_dict({r})"), "b3Filter": ("Dictionary", "b3n_gd::filter_to_dict({r})"),
    "b3SurfaceMaterial": ("Dictionary", "b3n_gd::surface_material_to_dict({r})"), "b3Sphere": ("Dictionary", "b3n_gd::sphere_to_dict({r})"),
    "b3Capsule": ("Dictionary", "b3n_gd::capsule_to_dict({r})"), "b3CastOutput": ("Dictionary", "b3n_gd::cast_output_to_dict({r})"),
    "b3WorldCastOutput": ("Dictionary", "b3n_gd::world_cast_output_to_dict({r})"), "b3RayResult": ("Dictionary", "b3n_gd::ray_result_to_dict({r})"),
    "b3BodyCastResult": ("Dictionary", "b3n_gd::body_cast_result_to_dict({r})"), "b3BodyTOIResult": ("Dictionary", "b3n_gd::body_toi_result_to_dict({r})"),
    "b3BodyPlaneResult": ("Dictionary", "b3n_gd::body_plane_result_to_dict({r})"),
    "b3SegmentDistanceResult": ("Dictionary", "b3n_gd::segment_distance_result_to_dict({r})"), "b3TreeStats": ("Dictionary", "b3n_gd::tree_stats_to_dict({r})"),
    "b3Manifold": ("Dictionary", "b3n_gd::manifold_to_dict({r})"), "b3TOIOutput": ("Dictionary", "b3n_gd::toi_output_to_dict({r})"),
    "b3RecPlayerInfo": ("Dictionary", "b3n_gd::rec_player_info_to_dict({r})"), "b3RecQueryHit": ("Dictionary", "b3n_gd::rec_query_hit_to_dict({r})"),
    "b3CompoundCapsule": ("Dictionary", "b3n_gd::compound_capsule_to_dict({r}, true)"),
    "b3CompoundSphere": ("Dictionary", "b3n_gd::compound_sphere_to_dict({r}, true)"),
    "PullStepResult": ("Dictionary", "b3n_gd::pull_step_result_to_dict({r})"), "DebugDrawData": ("Dictionary", "b3n_gd::debug_draw_data_to_dict({r})"),
    "OwnedBodyEvents": ("Dictionary", "b3n_gd::body_events_to_dict({r})"), "OwnedSensorEvents": ("Dictionary", "b3n_gd::sensor_events_to_dict({r})"),
    "OwnedContactEvents": ("Dictionary", "b3n_gd::contact_events_to_dict({r})"), "OwnedJointEvents": ("Dictionary", "b3n_gd::joint_events_to_dict({r})"),
    "OwnedContactData": ("Dictionary", "b3n_gd::contact_data_to_dict({r})"), "OwnedLocalManifold": ("Dictionary", "b3n_gd::local_manifold_to_dict({r})"),
    "WorldOverlapResults": ("Dictionary", "b3n_gd::world_overlap_results_to_dict({r})"), "WorldCastResults": ("Dictionary", "b3n_gd::world_cast_results_to_dict({r})"),
    "ShapeDistanceResult": ("Dictionary", "b3n_gd::shape_distance_result_to_dict({r})"), "ScaleBoxResult": ("Dictionary", "b3n_gd::scale_box_result_to_dict({r})"),
    "HullInfo": ("Dictionary", "b3n_gd::hull_info_to_dict({r})"), "MeshInfo": ("Dictionary", "b3n_gd::mesh_info_to_dict({r})"),
    "HeightFieldInfo": ("Dictionary", "b3n_gd::height_field_info_to_dict({r})"), "ShapeMeshInfo": ("Dictionary", "b3n_gd::mesh_info_to_dict({r})"),
    "CompoundInfo": ("Dictionary", "b3n_gd::compound_info_to_dict({r})"), "CompoundChildInfo": ("Dictionary", "b3n_gd::compound_child_to_dict({r})"),
    "CompoundHullEntry": ("Dictionary", "b3n_gd::compound_hull_to_dict({r})"), "CompoundMeshEntry": ("Dictionary", "b3n_gd::compound_mesh_to_dict({r})"),
    "TreeQueryResult": ("Dictionary", "b3n_gd::tree_query_result_to_dict({r})"), "TreeClosestResult": ("Dictionary", "b3n_gd::tree_closest_result_to_dict({r})"),
    "TreeCastResult": ("Dictionary", "b3n_gd::tree_cast_result_to_dict({r})"),
    "b3WorldDef": ("Dictionary", "b3n_gd::world_def_to_dict({r})"), "b3BodyDef": ("Dictionary", "b3n_gd::body_def_to_dict({r})"),
    "b3ShapeDef": ("Dictionary", "b3n_gd::shape_def_to_dict({r})"), "b3QueryFilter": ("Dictionary", "b3n_gd::query_filter_to_dict({r})"),
    "b3ExplosionDef": ("Dictionary", "b3n_gd::explosion_def_to_dict({r})"), "b3DebugDraw": ("Dictionary", "b3n_gd::debug_draw_to_dict({r})"),
    "b3ParallelJointDef": ("Dictionary", "b3n_gd::parallel_joint_def_to_dict({r})"), "b3MotionLockJointDef": ("Dictionary", "b3n_gd::motion_lock_joint_def_to_dict({r})"),
    "b3DistanceJointDef": ("Dictionary", "b3n_gd::distance_joint_def_to_dict({r})"), "b3MotorJointDef": ("Dictionary", "b3n_gd::motor_joint_def_to_dict({r})"),
    "b3MoverJointDef": ("Dictionary", "b3n_gd::mover_joint_def_to_dict({r})"), "b3PogoJointDef": ("Dictionary", "b3n_gd::pogo_joint_def_to_dict({r})"),
    "b3FilterJointDef": ("Dictionary", "b3n_gd::filter_joint_def_to_dict({r})"), "b3PrismaticJointDef": ("Dictionary", "b3n_gd::prismatic_joint_def_to_dict({r})"),
    "b3RevoluteJointDef": ("Dictionary", "b3n_gd::revolute_joint_def_to_dict({r})"), "b3SphericalJointDef": ("Dictionary", "b3n_gd::spherical_joint_def_to_dict({r})"),
    "b3TireJointDef": ("Dictionary", "b3n_gd::tire_joint_def_to_dict({r})"), "b3WeldJointDef": ("Dictionary", "b3n_gd::weld_joint_def_to_dict({r})"),
    "b3WheelJointDef": ("Dictionary", "b3n_gd::wheel_joint_def_to_dict({r})"),
}
VECTOR_RETURNS = {
    "b3Vec3": ("PackedVector3Array", "b3n_gd::vec3_list_to_gd({r})"), "int64_t": ("PackedInt64Array", "b3n_gd::int64_list_to_gd({r})"),
    "int32_t": ("PackedInt32Array", "b3n_gd::int32_list_to_gd({r})"), "int": ("PackedInt32Array", "b3n_gd::int32_list_to_gd({r})"),
    "float": ("PackedFloat32Array", "b3n_gd::float_list_to_gd({r})"), "uint8_t": ("PackedByteArray", "b3n_gd::byte_list_to_gd({r})"),
}
ARRAY_ELEM_RETURNS = {
    "QueryTriangle": "query_triangle_to_dict", "WorldMoverPlane": "world_mover_plane_to_dict", "b3Manifold": "manifold_to_dict",
    "b3BodyPlaneResult": "body_plane_result_to_dict", "OwnedContactData": "contact_data_to_dict", "b3SurfaceMaterial": "surface_material_to_dict",
    "b3CollisionPlane": "collision_plane_to_dict", "OwnedRecQueryInfo": "rec_query_info_to_dict",
}
ENUM_PARAMS = {"MixingRule": "static_cast<b3n::MixingRule>({n})"}
ENUM_RETURNS = {"b3BodyType", "b3ShapeType", "b3JointType", "MixingRule"}


def snake(name):
    return re.sub(r"(?<!^)(?=[A-Z])", "_", name).lower()


def declarations():
    text = CORE.read_text(encoding="utf-8").splitlines()
    out, i, skip = [], 0, False
    while i < len(text):
        line = text[i]
        if re.match(r"^(struct|class|enum)\b", line):
            skip = not line.rstrip().endswith(";")
            i += 1
            continue
        if skip:
            if line.startswith("};"):
                skip = False
            i += 1
            continue
        m = re.match(r"^(?!inline)([A-Za-z_][\w:<> ,]*?)\s+(\w+)\(", line)
        if not m:
            i += 1
            continue
        decl = line
        while ";" not in decl:
            i += 1
            decl += " " + text[i].strip()
        out.append(" ".join(decl.split())[:-1])
        i += 1
    return out


def parse(decl):
    m = re.match(r"^(.+)\s+(\w+)\((.*)\)$", decl)
    if not m:
        return None
    ret, name, args = m.group(1).strip(), m.group(2), m.group(3).strip()
    params = []
    depth, cur = 0, ""
    for ch in args:
        if ch in "<(":
            depth += 1
        elif ch in ">)":
            depth -= 1
        if ch == "," and depth == 0:
            params.append(cur.strip())
            cur = ""
        else:
            cur += ch
    if cur.strip():
        params.append(cur.strip())
    parsed = []
    for p in params:
        p, default = (p.split("=", 1) + [None])[:2]
        p = p.strip()
        pm = re.match(r"^(const\s+)?([\w:<>]+)\s*([&*])?\s*(\w+)$", p)
        if not pm:
            return None
        parsed.append({"const": bool(pm.group(1)), "type": pm.group(2), "ref": pm.group(3) or "", "name": pm.group(4),
                       "default": default.strip() if default else None})
    return ret, name, parsed


def param_rule(p, fname):
    """Returns (godot_type, expr, locals, ok)."""
    t, n, ref = p["type"], "p_" + p["name"], p["ref"]
    if ref == "*":
        return None
    if ref == "&" and not p["const"]:
        return None  # out/in-out parameter, hand-written
    if t.startswith("std::vector<"):
        elem = t[len("std::vector<"):-1]
        if elem not in VECTOR_PARAMS:
            return None
        godot_type, expr = VECTOR_PARAMS[elem]
        return godot_type, expr.format(n=n), [], True
    if t in VECTOR_PARAMS and t not in ("int",):
        pass
    if t in DICT_PARAMS:
        expr, locals_ = DICT_PARAMS[t]
        storage = "_" + p["name"]
        ls = [l.format(name_storage=storage + "_name", mats_storage=storage + "_mats") for l in locals_]
        return "Dictionary", expr.format(n=n, name_storage=storage + "_name", mats_storage=storage + "_mats"), ls, True
    if t in VALUE_PARAMS:
        return VALUE_PARAMS[t], VALUE_EXPR.get(t, "{n}").format(n=n), [], True
    if t in ENUM_PARAMS:
        return "int", ENUM_PARAMS[t].format(n=n), [], True
    if t.startswith("b3") and t[2:3].islower():
        # Box3D C enums (b3BodyType, ...) are passed as ints
        return "int", ("(%s){n}" % t).format(n=n), [], True
    if t.startswith("b3"):
        return "int", ("(%s)(int){n}" % t).format(n=n), [], True
    return None


def return_rule(ret):
    if ret in RETURNS:
        godot_type, expr = RETURNS[ret]
        return godot_type, (expr.format(r="result") if expr else None), None
    if ret.startswith("std::vector<"):
        elem = ret[len("std::vector<"):-1]
        if elem in VECTOR_RETURNS:
            godot_type, expr = VECTOR_RETURNS[elem]
            return godot_type, expr.format(r="result"), None
        if elem in ARRAY_ELEM_RETURNS:
            return "TypedArray<Dictionary>", None, "b3n_gd::" + ARRAY_ELEM_RETURNS[elem]
        if elem == "int":
            return "PackedInt32Array", "b3n_gd::int32_list_to_gd(result)", None
        return None
    if ret in ENUM_RETURNS:
        return "int", "(int)(result)", None
    return None


def godot_default(value, godot_type):
    if value is None:
        return None
    if godot_type == "bool":
        return "true" if value == "true" else "false"
    if value.endswith("f"):
        return value[:-1]
    if godot_type in ("int", "int32_t", "int64_t"):
        return str(int(value, 0))
    if godot_type == "float":
        return value
    return None  # non-trivial defaults are not supported by the binder


def is_b3n_type(ret):
    """True for result structs declared in namespace b3n (the module's own, not Box3D's b3* types)."""
    if ret.startswith("std::vector<"):
        return is_b3n_type(ret[len("std::vector<"):-1])
    return not re.match(r"^(b3|std::|uint|int|float|bool|size_t|void|double)", ret) and ret not in ("MixingRule",)


def qualify(ret):
    """Prefix b3n result types so generated bodies compile outside namespace b3n."""
    if ret.startswith("std::vector<"):
        return "std::vector<" + qualify(ret[len("std::vector<"):-1]) + ">"
    return "b3n::" + ret if is_b3n_type(ret) else ret

def main():
    decls = declarations()
    bound, manual, errors = [], [], []
    for d in decls:
        parsed = parse(d)
        if not parsed:
            errors.append("unparsed: " + d)
            continue
        ret, name, params = parsed
        if name in HAND_WRITTEN:
            manual.append(d)
            continue
        rules = [param_rule(p, name) for p in params]
        rrule = return_rule(ret)
        if None in rules or rrule is None:
            manual.append(d)
            continue
        method_params, call_args, locals_, bind_names, bind_defs = [], [], [], [], []
        ok = True
        for p, (godot_type, expr, ls, _) in zip(params, rules):
            method_params.append("%s p_%s" % (godot_type, p["name"]))
            call_args.append(expr)
            locals_.extend(ls)
            bind_names.append('"%s"' % p["name"])
            if p["default"] is not None:
                dflt = godot_default(p["default"], godot_type)
                if dflt is None:
                    ok = False
                    break
                bind_defs.append("DEFVAL(%s)" % dflt)
        if not ok:
            manual.append(d)
            continue
        godot_ret, ret_expr, elem_conv = rrule
        core_ret = "b3n::" + ret if is_b3n_type(ret) else ret
        bound.append({"ret": godot_ret, "name": name, "params": method_params, "args": call_args, "locals": locals_,
                      "core": "b3n::" + name, "ret_expr": ret_expr, "elem": elem_conv, "bind_names": bind_names, "bind_defs": bind_defs,
                      "core_ret": ret})

    header = ['// Generated by tools/gen_native_bindings.py from box3d_native_core.h; do not edit by hand.',
              '#pragma once', '', '#include <godot_cpp/classes/ref_counted.hpp>', '#include <godot_cpp/core/class_db.hpp>',
              '#include <godot_cpp/variant/aabb.hpp>', '#include <godot_cpp/variant/basis.hpp>',
              '#include <godot_cpp/variant/dictionary.hpp>', '#include <godot_cpp/variant/packed_byte_array.hpp>',
              '#include <godot_cpp/variant/packed_float32_array.hpp>', '#include <godot_cpp/variant/packed_int32_array.hpp>',
              '#include <godot_cpp/variant/packed_int64_array.hpp>', '#include <godot_cpp/variant/packed_vector3_array.hpp>',
              '#include <godot_cpp/variant/quaternion.hpp>', '#include <godot_cpp/variant/string.hpp>',
              '#include <godot_cpp/variant/transform3d.hpp>', '#include <godot_cpp/variant/typed_array.hpp>',
              '#include <godot_cpp/variant/vector2.hpp>', '#include <godot_cpp/variant/vector3.hpp>', '',
              '#include "box3d_native_manual.h"',
              '', 'namespace godot {', '',
              '// Every Box3D C API function, as bound methods. Ids are the library\'s own bit-packed ids (int64); convert Godot',
              '// RIDs with the *_id_from_rid helpers. Structs are Dictionaries with snake_case keys; see doc_classes/Box3DNative.xml.',
              '// Hand-written members (RID converters, out-parameter functions) are declared in the include below.',
              'class Box3DNative : public RefCounted {', '\tGDCLASS(Box3DNative, RefCounted);', '',
              '\tstatic void _bind_methods();', '',
              'public:', '#include "box3d_native_manual_decl.inc"', '',
              '']
    cpp = ['// Generated by tools/gen_native_bindings.py from box3d_native_core.h; do not edit by hand.',
           '#include "native/box3d_native.gen.h"', '', '#include "native/box3d_native_convert.h"', '', '#include "../box3d_globals.h"', '',
           'using namespace godot;', '']
    for f in bound:
        header.append("\t%s %s(%s);" % (f["ret"], f["name"], ", ".join(f["params"]) or ""))
    header.append('')
    cpp.append("void Box3DNative::_bind_methods() {")
    cpp.append("\t_bind_manual_methods();")
    manual_hdr = ['// Generated by tools/gen_native_bindings.py from box3d_native_core.h; do not edit by hand.', '#pragma once',
                  '#include <godot_cpp/classes/ref_counted.hpp>', '#include <godot_cpp/core/class_db.hpp>', '#include <godot_cpp/variant/typed_array.hpp>', '']
    for f in bound:
        cpp.append('\tClassDB::bind_method(D_METHOD("%s"%s), &Box3DNative::%s%s);' % (
            f["name"], "".join(", " + n for n in f["bind_names"]), f["name"], (", " + ", ".join(f["bind_defs"])) if f["bind_defs"] else ""))
    cpp.append("}")
    for f in bound:
        body = []
        for l in f["locals"]:
            body.append("\t%s;" % l)
        body.append("\t%s%s(%s);" % ("%s result = " % qualify(f["core_ret"]) if f["ret"] != "void" else "", f["core"], ", ".join(f["args"])))
        if f["ret"] == "void":
            pass
        elif f["elem"]:
            body.append("\tTypedArray<Dictionary> out;")
            body.append("\tfor (const auto &item : result) {")
            body.append("\t\tout.push_back(%s(item));" % f["elem"])
            body.append("\t}")
            body.append("\treturn out;")
        else:
            body.append("\treturn %s;" % f["ret_expr"])
        cpp.append("")
        cpp.append("%s Box3DNative::%s(%s) {" % (f["ret"], f["name"], ", ".join(f["params"])))
        cpp.extend(body)
        cpp.append("}")

    OUT_H.write_text("\n".join(header) + "\n};\n\n} // namespace godot\n", encoding="utf-8")
    OUT_CPP.write_text("\n".join(cpp) + "\n", encoding="utf-8")
    write_csharp(bound)
    print("bound %d functions into %s" % (len(bound), OUT_H.name))
    print("\nhand-written / not auto-bound (%d):" % len(manual))
    for m in manual:
        print("  " + m)
    for e in errors:
        print(e)


# ---------------------------------------------------------------------------------------------
# C# wrapper: one typed method per bound function, generated from the same table as the C++.
# ---------------------------------------------------------------------------------------------

CSHARP_TYPE = {
    "int": "int", "int32_t": "int", "int64_t": "long", "float": "float", "bool": "bool", "String": "string",
    "Vector3": "Vector3", "Vector2": "Vector2", "Quaternion": "Quaternion", "Transform3D": "Transform3D", "AABB": "Aabb",
    "Basis": "Basis", "Plane": "Plane", "Dictionary": "Godot.Collections.Dictionary", "RID": "Rid",
    "PackedVector3Array": "Vector3[]", "PackedInt64Array": "long[]", "PackedInt32Array": "int[]", "PackedFloat32Array": "float[]",
    "PackedByteArray": "byte[]", "TypedArray<Dictionary>": "Godot.Collections.Array<Godot.Collections.Dictionary>",
}
CSHARP_FROM_VARIANT = {
    "int": "AsInt32()", "int64_t": "AsInt64()", "float": "AsSingle()", "bool": "AsBool()", "String": "AsString()",
    "Vector3": "AsVector3()", "Vector2": "AsVector2()", "Quaternion": "AsQuaternion()", "Transform3D": "AsTransform3D()",
    "AABB": "AsAabb()", "Basis": "AsBasis()", "Plane": "AsPlane()", "Dictionary": "AsGodotDictionary()",
    "PackedVector3Array": "AsVector3Array()", "PackedInt64Array": "AsInt64Array()", "PackedInt32Array": "AsInt32Array()",
    "PackedFloat32Array": "AsFloat32Array()", "PackedByteArray": "AsByteArray()",
    "TypedArray<Dictionary>": "AsGodotArray<Godot.Collections.Dictionary>()",
}
CSHARP_KEYWORDS = {"base", "out", "in", "object", "string", "params", "default", "lock", "ref", "event", "operator", "this", "new", "for", "if", "do"}


def pascal(snake):
    parts = snake.split("_")
    return "".join(p[:1].upper() + p[1:] if p else "" for p in parts)


def csharp_default(value, godot_type):
    if value is None:
        return None
    if godot_type == "bool":
        return value
    if godot_type in ("int", "int32_t", "int64_t"):
        return str(int(value, 0)) + ("L" if godot_type == "int64_t" else "")
    if godot_type == "float":
        return value if value.endswith("f") else value + "f"
    return None


def write_csharp(bound):
    out_dir = ROOT / "csharp"
    out_dir.mkdir(exist_ok=True)
    lines = [
        "// Generated by tools/gen_native_bindings.py; do not edit by hand. Hand-written members live in",
        "// Box3DNative.Manual.cs, Box3DDynamicTree.cs and Box3DReplayPlayer.cs.",
        "using Godot;",
        "using Godot.Collections;",
        "",
        "namespace Gde",
        "{",
        "    /// <summary>",
        "    /// Direct, typed access to the Box3D C API through the Box3DNative extension class.",
        "    /// Ids are the library's own bit-packed ids; get them from Godot RIDs with the *FromRid methods in the manual part.",
        "    /// Structs travel as Dictionaries with snake_case keys; the keys of every Dictionary are listed in",
        "    /// doc_classes/Box3DNative.xml next to the method.",
        "    /// </summary>",
        "    public sealed partial class Box3DNative : GdeObject",
        "    {",
        "        public Box3DNative() : base(\"Box3DNative\") { }",
        "",
    ]
    for f in bound:
        sig, args, names = [], [], []
        for godot_type, raw in zip([p.split(" ")[0] for p in f["params"]], f["params"]):
            name = raw.split(" p_", 1)[1] if " p_" in raw else raw
            pname = "@" + name if name in CSHARP_KEYWORDS else name
            cs = CSHARP_TYPE[godot_type]
            sig.append("%s %s" % (cs, pname))
            args.append("Variant.CreateFrom(%s)" % pname)
            names.append(name)
        # optional parameters must come last; the core declares them last already
        defaults = {}
        for d, raw in zip(f["bind_defs"], [p for p in f["params"] if "=" in p]):
            defaults[raw.split(" p_", 1)[1].split(" =", 1)[0]] = d[len("DEFVAL("):-1]
        sig_full = []
        for s in sig:
            pname = s.split(" ")[1].lstrip("@")
            if pname in defaults:
                sig_full.append("%s = %s" % (s, csharp_default(defaults[pname], s.split(" ")[0])))
            else:
                sig_full.append(s)
        ret = CSHARP_TYPE.get(f["ret"], "void")
        call = 'Call("%s"%s)' % (f["name"], "".join(", " + a for a in args))
        expr = call + (("." + CSHARP_FROM_VARIANT[f["ret"]]) if f["ret"] != "void" else "")
        lines.append("        /// <summary>Calls Box3DNative.%s.</summary>" % f["name"])
        if f["ret"] == "void":
            lines.append("        public void %s(%s) => %s;" % (pascal(f["name"]), ", ".join(sig_full), expr))
        else:
            lines.append("        public %s %s(%s) => %s;" % (ret, pascal(f["name"]), ", ".join(sig_full), expr))
        lines.append("")
    lines.extend(["    }", "}", ""])
    (out_dir / "Box3DNative.Generated.cs").write_text("\n".join(lines), encoding="utf-8")


if __name__ == "__main__":
    main()
