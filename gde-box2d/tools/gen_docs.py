#!/usr/bin/env python3
"""Writes doc_classes/Box2DNative*.xml from the bound methods and their declarations in src/native/*.h.

Each entry names the Box2D C function the method forwards to, so the editor's help doubles as an index into the
library API. Re-run after changing the bindings:  tools/python/python/python.exe tools/gen_docs.py
"""

import re
import xml.dom.minidom
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
NATIVE = ROOT / "src/native"

XML_TYPE = {
    "int": "int", "int32_t": "int", "int64_t": "int", "uint32_t": "int", "uint64_t": "int", "size_t": "int", "float": "float", "bool": "bool",
    "String": "String", "Vector2": "Vector2", "Transform2D": "Transform2D", "Rect2": "Rect2", "Dictionary": "Dictionary",
    "TypedArray<Dictionary>": "TypedArray[Dictionary]", "RID": "RID", "Variant": "Variant",
    "PackedVector2Array": "PackedVector2Array", "PackedInt64Array": "PackedInt64Array", "PackedInt32Array": "PackedInt32Array",
    "PackedFloat32Array": "PackedFloat32Array", "PackedByteArray": "PackedByteArray", "Array": "Array",
}


def b2_name(method_name):
    parts = method_name.split("_")
    return "b2" + "".join(p[:1].upper() + p[1:] for p in parts[:1]) + "_" + "".join(p[:1].upper() + p[1:] for p in parts[1:])


def escape(text):
    return text.replace("&", "&amp;").replace("<", "&lt;")


def declarations():
    """name -> (return type, [(param name, type, default)]) for every method declared in src/native/*.h."""
    decls = {}
    for header in sorted(NATIVE.glob("*.h")):
        text = header.read_text(encoding="utf-8", errors="ignore")
        text = re.sub(r"//[^\n]*", "", text)
        for m in re.finditer(r"\n\t([\w:<>, ]+?)\s+(\w+)\(([^;{}]*)\)\s*(?:const\s*)?;", text):
            ret, name, args = m.group(1).strip(), m.group(2), m.group(3).strip()
            if name.startswith("_bind") or name in ("GDCLASS",):
                continue
            params = []
            for p in [a.strip() for a in args.split(",") if a.strip()]:
                q = re.match(r"^(?:const\s+)?([\w:<>, ]+?)\s*&?\s*(\w+)(?:\s*=\s*(.+))?$", p)
                if not q:
                    params = None
                    break
                params.append((q.group(2), q.group(1).strip(), (q.group(3) or "").strip()))
            if params is not None and name not in decls:
                decls[name] = (ret, params)
    return decls


def class_doc(class_name, brief, description, methods, decls):
    out = [
        '<?xml version="1.0" encoding="UTF-8" ?>',
        '<class name="%s" inherits="RefCounted" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" xsi:noNamespaceSchemaLocation="https://godotengine.org/tool/class.xsd">' % class_name,
        "\t<brief_description>", "\t\t%s" % escape(brief), "\t</brief_description>",
        "\t<description>", "\t\t%s" % escape(description), "\t</description>",
        "\t<tutorials>", "\t</tutorials>", "\t<methods>",
    ]
    documented = 0
    for name in methods:
        if name not in decls:
            print("  no declaration found for", class_name, name)
            continue
        ret, params = decls[name]
        out.append("\t\t<method name=\"%s\">" % name)
        if ret != "void":
            out.append("\t\t\t<return type=\"%s\" />" % XML_TYPE.get(ret, "Variant"))
        for index, (pname, ptype, default) in enumerate(params):
            extra = ""
            if default:
                d = default[:-1] if default.endswith("f") else default
                extra = " default=\"%s\"" % d if re.match(r"^-?\d+(\.\d+)?|^(true|false)$", d) else ""
            out.append("\t\t\t<param index=\"%d\" name=\"%s\" type=\"%s\"%s />" % (index, pname, XML_TYPE.get(ptype, "Variant"), extra))
        out.append("\t\t\t<description>")
        out.append("\t\t\tForwards to [code]%s[/code] in the Box2D C API, which documents each argument." % escape(b2_name(name)))
        out.append("\t\t\t</description>")
        out.append("\t\t</method>")
        documented += 1
    out.extend(["\t</methods>", "</class>", ""])
    path = ROOT / "doc_classes" / (class_name + ".xml")
    path.parent.mkdir(exist_ok=True)
    path.write_text("\n".join(out), encoding="utf-8")
    xml.dom.minidom.parse(str(path))  # well-formedness check
    print("wrote %s (%d methods)" % (path.relative_to(ROOT), documented))


def main():
    decls = declarations()
    bound = {}
    for source in sorted(NATIVE.glob("*.cpp")):
        for m in re.finditer(r'ClassDB::bind_method\(D_METHOD\("(\w+)"[^)]*\),\s*&(\w+)::(\w+)', source.read_text(encoding="utf-8", errors="ignore")):
            bound.setdefault(m.group(2), []).append(m.group(3))
    class_doc("Box2DNative", "Direct access to the Box2D C API.",
              "Every public Box2D function, as bound methods. Ids are the library's own bit-packed ids (integers); convert Godot RIDs with the [code]*_id_from_rid[/code] methods. Structures travel as Dictionaries with snake_case keys that mirror the Box2D C fields. Method names are the Box2D function names in snake_case; each method's description names the C function it calls. This class is stateless: create one instance and call any method.",
              bound.get("Box2DNative", []), decls)
    for other, methods in bound.items():
        if other != "Box2DNative":
            class_doc(other, "Part of the Box2D C API exposed by the Box2D GDExtension.",
                      "A stateful Box2D object. Method names are the Box2D function names in snake_case; each method's description names the C function it calls.",
                      methods, decls)


if __name__ == "__main__":
    main()
