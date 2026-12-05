import("core.project.config")

function source(target, workspace)
    local adapter = import("adapter", {rootdir=path.join(workspace, "egp-tools/xmake/dependencies")})
    local options = adapter.options(target)
    local layout_helper = import("layout", {rootdir=path.join(workspace, "egp-tools/xmake")})
    options.data_root = layout_helper.generated_root(workspace, config.get("egp_generated_root"))
    options.root = workspace
    local layout = adapter.plan("gpui", options)
    local relative = path.relative(layout.prefix, options.data_root):gsub("\\", "/")
    assert(relative ~= ".." and relative:sub(1,3) ~= "../" and not path.is_absolute(relative),
        "GPUI source adapter must honor selected generated root before qualification")
    assert(layout.backend == "qualified-source", "GPUI adapter must qualify sources only; native compilation belongs to the GDE graph")
    return layout
end

function qualify(target, workspace)
    local vendor = target:dep("egp-vendor-gpui")
    assert(vendor, "GPUI source qualification prerequisite missing")
    local adapter = import("adapter", {rootdir=path.join(workspace, "egp-tools/xmake/dependencies")})
    local options = adapter.options(target)
    local layout_helper = import("layout", {rootdir=path.join(workspace, "egp-tools/xmake")})
    options.data_root = layout_helper.generated_root(workspace, config.get("egp_generated_root"))
    options.root = workspace
    local layout = source(target, workspace)
    -- before_build hooks may precede phony dependency on_build callbacks. Run
    -- the source-only producer here too, ensuring first-ever builds are valid.
    adapter.build("gpui", options)
    import("core.base.json")
    assert(os.isfile(layout.receipt), "GPUI source qualification receipt missing")
    local receipt = json.loadfile(layout.receipt)
    assert(receipt.backend == "qualified-source" and receipt.state == "DONE" and receipt.source_unchanged == true,
        "GPUI requires completed source-only qualification; overlapping vendor native build is not accepted")
    assert(#receipt.commands == 0, "GPUI qualification must not invoke another native build")
    target:data_set("egp.gpui.source.receipt", layout.receipt)
end

function platform(target, workspace)
    qualify(target, workspace)
    if target:is_plat("linux") then
        import("core.base.json")
        local layout = import("layout", {rootdir=path.join(workspace, "egp-tools/xmake")})
        local data_root = layout.generated_root(workspace, config.get("egp_generated_root"))
        local receipt = path.join(data_root, "build/xmake", target:plat(), target:arch(),
            config.get("mode") or "debug", "gde/gpui-platform.json")
        local raw = os.iorunv(config.get("egp_python") or "python3",
            {path.join(workspace, "egp-gde/xmake/gpui-platform.py"), "--root", workspace, "--data-root", data_root, "--output", receipt})
        local info = json.decode(raw)
        -- Only include paths and external dependency defines propagate. Private
        -- exception/RTTI/optimization flags belong solely to the GPUI core.
        for _, flag in ipairs(info.cflags) do
            if flag:sub(1,2) == "-I" then target:add("includedirs", flag:sub(3), {public=true})
            else target:add("cxflags", flag, {public=true, force=true}) end
        end
        if #info.defines > 0 then target:add("defines", info.defines, {public=true}) end
        for _, flag in ipairs(info.ldflags) do
            if flag:sub(1,2) == "-l" then target:add("syslinks", flag:sub(3), {public=true})
            elseif flag:sub(1,2) == "-L" then target:add("linkdirs", flag:sub(3), {public=true})
            else target:add("ldflags", flag, {public=true, force=true}) end
        end
        target:add("syslinks", "m", "pthread", {public=true})
        target:data_set("egp.gpui.platform.receipt", receipt)
    end
end
