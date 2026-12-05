-- Runtime helper imports execute in xmake's build sandbox, not parser scope.
import("core.project.config")

function qualify(target, workspace)
    local arch = target:arch() == "x64" and "x86_64" or target:arch()
    assert(target:is_plat("windows") and arch == "x86_64", "DuckDB requires the pinned Windows x64 SDK; Linux unsupported")
    assert(config.get("egp_precision") ~= "double", "DuckDB requires single precision and the standard threaded EGP-CPP build")
    target:data_set("egp.workspace.root", workspace)
    local adapter = import("adapter", {rootdir=path.join(workspace, "egp-tools/xmake/dependencies")})
    local opt = adapter.options(target)
    local layout_helper = import("layout", {rootdir=path.join(workspace, "egp-tools/xmake")})
    opt.data_root = layout_helper.generated_root(workspace, config.get("egp_generated_root"))
    local planned = adapter.plan("duckdb", opt)
    local relative = path.relative(planned.prefix, opt.data_root):gsub("\\", "/")
    assert(relative ~= ".." and relative:sub(1,3) ~= "../" and not path.is_absolute(relative),
        "DuckDB SDK adapter must honor selected generated root before staging")
    adapter.build("duckdb", opt)
    return adapter.attach(target, "duckdb", opt)
end
