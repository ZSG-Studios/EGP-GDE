-- Native first-party addon graph. Vendor native builds are separate adapters.
set_allowedplats("linux", "windows")
local root = path.directory(os.scriptdir())
local data_root = get_config("egp_generated_root") or path.join(root, ".egp-data")
includes("xmake/addons.lua")
includes("xmake/cpp-consumers.lua")
includes("gde-*/xmake.lua")

target("egp-base-native")
    set_kind("phony")
    set_default(false)
    add_deps("egp-addon-box2d", "egp-addon-box3d", "egp-addon-litenet",
             "egp-addon-friflo-ecs", "egp-addon-boxln-compat", "egp-addon-limboai", "egp-addon-opus")
target_end()

target("egp-base")
    set_kind("phony")
    set_default(false)
    add_deps("egp-base-native", "egp-managed-addon-gde-litenet", "egp-managed-addon-gde-friflo-ecs", "egp-managed-addon-gde-friflo-ln-compat")
target_end()

target("egp-addons-all")
    set_kind("phony")
    set_default(false)
    add_deps("egp-base", "egp-addon-glaze", "egp-addon-fastnoise2", "egp-addon-gpui", "egp-addon-duckdb")
target_end()

-- Wrapper regeneration depends on the compiled native addon set, and hashes the
-- installed payload/editor/generator inputs before deciding whether to rerun.
target("egp-addon-bindings")
    set_kind("phony")
    set_default(false)
    add_deps("egp-base-native", "egp-managed-csgen")
    if not get_config("egp_editor") then add_deps("egp-editor") end
    on_build(function (target)
        local editor = get_config("egp_editor")
        if not editor then
            local bundle = target:dep("egp-editor"):data("egp.editor.bundle")
            assert(bundle and bundle.editor and os.isfile(bundle.editor), "Matching egp-editor bundle must finish before wrapper generation")
            editor = bundle.editor
        end
        local layout = import("layout", {rootdir = path.join(root, "egp-tools/xmake")})
        local prefix = layout.install_prefix(root, target:plat(), target:arch(), get_config("mode") or "debug", get_config("egp_install_prefix"), get_config("egp_generated_root"))
        os.execv(get_config("egp_python") or (is_host("windows") and "python" or "python3"),
            {path.join(root, "egp-gde/xmake/bindings.py"), "--root", root, "--data-root", data_root, "--editor", editor,
             "--prefix", prefix, "--generator", target:dep("egp-managed-csgen"):data("egp.managed.csgen"), "--output", path.join(prefix, "addons/gde_shared/csharp/GdeGenerated.cs")})
    end)
target_end()
