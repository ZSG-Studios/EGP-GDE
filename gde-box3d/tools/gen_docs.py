#!/usr/bin/env python3
"""Writes doc_classes/Box3DNative.xml from the core the bindings are generated from.

Each entry names the Box3D C function the method forwards to, so the editor's help doubles as an index into the
library API. Re-run after changing the core:  tools/python/python/python.exe tools/gen_docs.py
"""

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import gen_native_bindings as gen  # noqa: E402  (same declaration parsing and type tables as the bindings)

DECL = ROOT / "src/native/box3d_native_manual_decl.inc"
OUT = ROOT / "doc_classes/Box3DNative.xml"

XML_TYPE = {
    "int": "int", "int32_t": "int", "int64_t": "int", "float": "float", "bool": "bool", "String": "String", "Vector3": "Vector3", "Vector2": "Vector2",
    "Quaternion": "Quaternion", "Transform3D": "Transform3D", "AABB": "AABB", "Basis": "Basis", "Plane": "Plane",
    "Dictionary": "Dictionary", "TypedArray<Dictionary>": "TypedArray[Dictionary]", "RID": "RID",
    "PackedVector3Array": "PackedVector3Array", "PackedInt64Array": "PackedInt64Array", "PackedInt32Array": "PackedInt32Array",
    "PackedFloat32Array": "PackedFloat32Array", "PackedByteArray": "PackedByteArray",
}

MANUAL_DOC = {
    "world_id_from_rid": "Library id of a physics space RID. Returns 0 when the RID is not a Box3D space.",
    "body_id_from_rid": "Library id of a body RID. Returns 0 when the RID is not a Box3D body.",
    "area_id_from_rid": "Library id of an area RID. Returns 0 when the RID is not a Box3D area.",
    "shape_id_from_rid": "Library id of a shape on a body or area, by index. Returns 0 when there is no such shape.",
    "joint_id_from_rid": "Library id of a joint RID. Returns 0 when the RID is not a Box3D joint.",
    "get_milliseconds_and_reset": "X is the milliseconds elapsed since [param ticks]; Y is the new tick count to store.",
    "compute_cos_sin": "X is the cosine, Y the sine of [param radians].",
    "validate_replay": "True when [param data] is a replay this build can replay.",
    "compound_from_bytes": "Registers serialized compound bytes and returns the compound handle, or 0 on invalid data.",
    "validate_compound": "Returns the compound version [param bytes] were written with, or 0 when invalid.",
    "get_compound_capsule": "A compound child capsule as a Dictionary with a [code]valid[/code] key.",
    "get_compound_sphere": "A compound child sphere as a Dictionary with a [code]valid[/code] key.",
    "contact_is_valid": "True while the contact id (three ints) refers to a live contact.",
    "contact_get_data": "Contact data for a contact id: manifold, shape ids and normal.",
    "body_get_closest_point": "Keys: [code]distance[/code], [code]point[/code], [code]valid[/code].",
    "shape_get_mesh": "Keys: [code]mesh_handle[/code], [code]scale[/code], [code]valid[/code].",
    "world_dump_memory_stats": "Prints the world's memory statistics to the log.",
    "destroy_hull": "Frees a hull made with a hull builder. False when the handle is unknown.",
    "destroy_mesh": "Frees a mesh made with a mesh builder. False when the handle is unknown.",
    "destroy_height_field": "Frees a height field made with a height field builder. False when the handle is unknown.",
    "destroy_compound": "Frees a compound. False when the handle is unknown.",
    "destroy_recording_handle": "Frees a recording handle. False when the handle is unknown.",
    "cleanup_all_handles": "Frees every hull, mesh, height field, compound and recording handle still owned by this process.",
    "solve_planes": "Character mover plane solver. [param planes] are updated in place and returned as [code]planes[/code]; other keys: [code]position[/code], [code]velocity[/code], [code]iterations[/code].",
    "clip_vector": "Removes the part of [param vector] that points into any of the planes.",
}

MANUAL_PARAMS = {
    "world_id_from_rid": [("space", "RID", None)],
    "body_id_from_rid": [("body", "RID", None)],
    "area_id_from_rid": [("area", "RID", None)],
    "shape_id_from_rid": [("body_or_area", "RID", None), ("index", "int", "0")],
    "joint_id_from_rid": [("joint", "RID", None)],
    "get_compound_capsule": [("compound_handle", "int", None), ("index", "int", None)],
    "get_compound_sphere": [("compound_handle", "int", None), ("index", "int", None)],
    "contact_is_valid": [("contact_id", "PackedInt32Array", None)],
    "contact_get_data": [("contact_id", "PackedInt32Array", None)],
    "validate_replay": [("data", "PackedByteArray", None), ("worker_count", "int", "1")],
    "compound_from_bytes": [("bytes", "PackedByteArray", None)],
    "validate_compound": [("bytes", "PackedByteArray", None)],
    "solve_planes": [("target_delta", "Vector3", None), ("planes", "TypedArray<Dictionary>", None)],
    "clip_vector": [("vector", "Vector3", None), ("planes", "TypedArray<Dictionary>", None)],
}
MANUAL_RETURNS = {
    "world_id_from_rid": "int", "body_id_from_rid": "int", "area_id_from_rid": "int", "shape_id_from_rid": "int",
    "joint_id_from_rid": "int", "get_milliseconds_and_reset": "Vector2", "compute_cos_sin": "Vector2",
    "validate_replay": "bool", "compound_from_bytes": "int", "validate_compound": "int", "get_compound_capsule": "Dictionary",
    "get_compound_sphere": "Dictionary", "contact_is_valid": "bool", "contact_get_data": "Dictionary",
    "body_get_closest_point": "Dictionary", "shape_get_mesh": "Dictionary", "world_dump_memory_stats": "void",
    "destroy_hull": "bool", "destroy_mesh": "bool", "destroy_height_field": "bool", "destroy_compound": "bool",
    "destroy_recording_handle": "bool", "cleanup_all_handles": "void", "solve_planes": "Dictionary", "clip_vector": "Vector3",
}


def b3_name(core_name):
    return "b3" + "".join(p[:1].upper() + p[1:] for p in core_name.split("_"))


def escape(text):
    return text.replace("&", "&amp;").replace("<", "&lt;")


def emit(out, name, godot_ret, params, desc):
    out.append("\t\t<method name=\"%s\">" % name)
    if godot_ret != "void":
        out.append("\t\t\t<return type=\"%s\" />" % XML_TYPE.get(godot_ret, "Variant"))
    for index, (pname, godot_type, default) in enumerate(params):
        extra = ""
        if default is not None:
            extra = " default=\"%s\"" % gen.godot_default(default, godot_type)
        out.append("\t\t\t<param index=\"%d\" name=\"%s\" type=\"%s\"%s />" % (index, pname, XML_TYPE.get(godot_type, "Variant"), extra))
    out.append("\t\t\t<description>")
    out.append("\t\t\t%s" % escape(desc))
    out.append("\t\t\t</description>")
    out.append("\t\t</method>")


def main():
    out = [
        '<?xml version="1.0" encoding="UTF-8" ?>',
        '<class name="Box3DNative" inherits="RefCounted" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" xsi:noNamespaceSchemaLocation="https://godotengine.org/tool/class.xsd">',
        "\t<brief_description>",
        "\t\tDirect access to the Box3D C API.",
        "\t</brief_description>",
        "\t<description>",
        "\t\tEvery public Box3D function, as bound methods. Ids are the library's own bit-packed ids (integers); convert Godot RIDs with the [code]*_id_from_rid[/code] methods. Structures travel as Dictionaries with snake_case keys that mirror the Box3D C fields. Method names are the Box3D function names in snake_case; each method's description names the C function it calls.",
        "\t\tThis class is stateless: create one instance and call any method.",
        "\t</description>",
        "\t<tutorials>",
        "\t</tutorials>",
        "\t<methods>",
    ]
    count = 0
    for d in gen.declarations():
        parsed = gen.parse(d)
        if not parsed:
            continue
        ret, name, core_params = parsed
        if name in gen.HAND_WRITTEN:
            continue
        rules = [gen.param_rule(p, name) for p in core_params]
        rrule = gen.return_rule(ret)
        if None in rules or rrule is None:
            continue
        params = []
        for p, rule in zip(core_params, rules):
            godot_type = rule[0]
            default = gen.godot_default(p["default"], godot_type) if p["default"] is not None else None
            params.append((p["name"], godot_type, default))
        emit(out, name, rrule[0], params,
             "Forwards to [code]%s[/code] in the Box3D C API, which documents each argument." % b3_name(name))
        count += 1
    for name, desc in MANUAL_DOC.items():
        emit(out, name, MANUAL_RETURNS[name], MANUAL_PARAMS.get(name, []), desc)
        count += 1
    out.extend(["\t</methods>", "</class>", ""])
    OUT.parent.mkdir(exist_ok=True)
    OUT.write_text("\n".join(out), encoding="utf-8")
    print("wrote %s (%d methods)" % (OUT.relative_to(ROOT), count))


if __name__ == "__main__":
    main()
