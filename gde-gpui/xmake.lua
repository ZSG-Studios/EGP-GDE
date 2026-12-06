-- GPUI is a mixed first-party embedding core, compiled directly by xmake.
-- The dependency lane qualifies pinned readonly sources; it does not compile it.
local workspace = path.directory(path.directory(os.scriptdir()))
local data_root = get_config("egp_generated_root") or path.join(workspace, ".egp-data")
local module = os.scriptdir()
local output = path.join(data_root, "build/xmake/$(plat)/$(arch)/$(mode)/gde")
local windows_links = {"d2d1", "d3d11", "dxgi", "dcomp", "dwrite", "dwmapi", "psapi", "ole32",
    "uiautomationcore", "windowscodecs", "user32", "imm32", "gdi32", "gdiplus", "shlwapi",
    "uxtheme", "comctl32", "oleaut32", "shell32", "winhttp", "advapi32", "pdh"}

local function private_cpp_contract()
    set_languages("cxx20")
    set_runtimes("MT")
    add_defines("GPUI_NO_MAIN=1")
    if is_mode("debug") then set_optimize("none") else set_optimize("faster") end
    if is_plat("windows") then
        add_defines("_HAS_EXCEPTIONS=0", "UNICODE", "_UNICODE")
        add_cxxflags("/EHs-c-", "/GR-", "/utf-8", "/permissive-", "/wd4996", {force=true})
        add_cxxflags("/bigobj", {tools="cl", force=true})
        add_cxxflags("-Wno-missing-field-initializers", "-Wno-microsoft-exception-spec",
            "-Wno-delete-non-abstract-non-virtual-dtor", "-Wno-unused-command-line-argument", {tools="clang_cl", force=true})
    else
        add_cxxflags("-fno-exceptions", "-fno-rtti", "-fPIC", {force=true})
        if is_plat("linux") then
            -- Linked static core objects must not pin the addon through GNU unique symbols.
            add_cxxflags("-fno-gnu-unique", {tools="gcc"})
        end
    end
end

target("egp-gpui-quickjs")
    set_kind("static")
    set_default(false)
    set_policy("build.fence", true)
    set_languages("c11")
    set_runtimes("MT")
    set_targetdir(path.join(output, "lib"))
    set_objectdir(path.join(output, ".objs/egp-gpui-quickjs"))
    set_dependir(path.join(output, ".deps/egp-gpui-quickjs"))
    add_deps("egp-vendor-gpui")
    on_load(function(target)
        local gpui = import("gpui", {rootdir=path.join(workspace, "egp-gde/xmake")})
        local layout = gpui.source(target, workspace)
        target:add("files", layout.source_files["quickjs/quickjs.c"], {always_added=true})
        target:add("includedirs", layout.source_dir, path.join(layout.source_dir, "quickjs"))
    end)
    if is_plat("windows") then
        add_defines("_CRT_SECURE_NO_WARNINGS", "_CRT_NONSTDC_NO_DEPRECATE", "WIN32_LEAN_AND_MEAN", "_WIN32_WINNT=0x0601")
        add_cflags("/TC", "/utf-8", {force=true})
        add_cflags("/experimental:c11atomics", {tools="cl", force=true})
        add_cflags("/wd4018", "/wd4061", "/wd4098", "/wd4100", "/wd4127", "/wd4132", "/wd4146",
            "/wd4200", "/wd4242", "/wd4244", "/wd4245", "/wd4267", "/wd4334", "/wd4388",
            "/wd4389", "/wd4456", "/wd4457", "/wd4701", "/wd4702", "/wd4703", "/wd4710",
            "/wd4711", "/wd4820", "/wd4996", "/wd5045", {tools="cl", force=true})
    else
        add_defines("_GNU_SOURCE")
        add_cflags("-std=gnu11", "-funsigned-char", "-fPIC", "-Wno-implicit-fallthrough", "-Wno-sign-compare",
            "-Wno-missing-field-initializers", "-Wno-unused-parameter", "-Wno-unused-but-set-variable",
            "-Wno-unused-function", "-Wno-unused-result", "-Wno-array-bounds", {force=true})
    end
    before_build(function(target)
        local gpui = import("gpui", {rootdir=path.join(workspace, "egp-gde/xmake")})
        gpui.qualify(target, workspace)
    end)
target_end()

target("egp-gpui-core")
    set_kind("static")
    set_default(false)
    set_policy("build.fence", true)
    private_cpp_contract()
    set_targetdir(path.join(output, "lib"))
    set_objectdir(path.join(output, ".objs/egp-gpui-core"))
    set_dependir(path.join(output, ".deps/egp-gpui-core"))
    add_deps("egp-vendor-gpui", "egp-gpui-quickjs")
    add_files(path.join(module, "src/host/gpui_host.cpp"), path.join(module, "src/host/gpui_log.cpp"))
    add_includedirs(path.join(module, "src/host"), {public=true})
    on_load(function(target)
        local gpui = import("gpui", {rootdir=path.join(workspace, "egp-gde/xmake")})
        local layout = gpui.source(target, workspace)
        if target:is_plat("macosx") then
            target:add("files", layout.source_files["gpui.cpp"], {always_added=true, cxxflags={"-x", "objective-c++", "-fobjc-arc", "-Wno-deprecated-declarations"}})
        else target:add("files", layout.source_files["gpui.cpp"], {always_added=true}) end
        target:add("includedirs", layout.source_dir, {public=true})
    end)
    if is_plat("windows") then for _, link in ipairs(windows_links) do add_syslinks(link, {public=true}) end end
    if is_plat("macosx") then
        add_frameworks("Cocoa", "CoreServices", "CoreText", "CoreGraphics", "QuartzCore", "ImageIO", "IOKit",
            "WebKit", "AudioToolbox", "AVFoundation", "Speech", {public=true})
    end
    before_build(function(target)
        local gpui = import("gpui", {rootdir=path.join(workspace, "egp-gde/xmake")})
        gpui.platform(target, workspace)
    end)
target_end()

egp_gde_addon("gpui", nil, "cxx20")
target("egp-addon-gpui")
    -- No private exception/RTTI flags leak from the embedding core to Godot.
    add_deps("egp-gpui-core")
    add_includedirs(path.join(module, "src/host"))
target_end()

target("egp-test-gpui")
    set_kind("binary")
    set_default(false)
    private_cpp_contract()
    set_targetdir(path.join(output, "fixtures"))
    set_objectdir(path.join(output, ".objs/egp-test-gpui"))
    set_dependir(path.join(output, ".deps/egp-test-gpui"))
    add_deps("egp-gpui-core")
    add_files(path.join(module, "tests/test_gpui.cpp"))
    on_run(function(target)
        assert(target:is_plat("linux"), "This fixture's Windows branch opens native windows; separately scheduled runtime acceptance required")
        os.execv(target:targetfile(), {}, {curdir=target:targetdir()})
    end)
target_end()

target("egp-gpui-check")
    set_kind("phony")
    set_default(false)
    add_deps("egp-test-gpui")
    on_build(function(target)
        assert(target:is_plat("linux"), "GPUI fixture execution is currently scoped to Linux headless native checks")
        local fixture=target:dep("egp-test-gpui")
        os.execv(fixture:targetfile(), {}, {curdir=fixture:targetdir()})
    end)
target_end()

-- Lightweight ABI/link consumer remains runnable without desktop GPUI headers.
target("egp-test-gpui-quickjs")
    set_kind("binary")
    set_default(false)
    set_languages("c11")
    set_runtimes("MT")
    set_targetdir(path.join(output, "fixtures"))
    set_objectdir(path.join(output, ".objs/egp-test-gpui-quickjs"))
    set_dependir(path.join(output, ".deps/egp-test-gpui-quickjs"))
    add_deps("egp-gpui-quickjs")
    add_files(path.join(workspace, "egp-gde/xmake/tests/gpui_quickjs.c"))
    on_load(function(target)
        local gpui=import("gpui", {rootdir=path.join(workspace,"egp-gde/xmake")})
        local layout=gpui.source(target,workspace)
        target:add("includedirs",path.join(layout.source_dir,"quickjs"))
    end)
    if is_plat("linux") then add_syslinks("m", "pthread") end
    on_run(function(target) os.execv(target:targetfile(), {}, {curdir=target:targetdir()}) end)
target_end()

target("egp-gpui-quickjs-check")
    set_kind("phony")
    set_default(false)
    add_deps("egp-test-gpui-quickjs")
    on_build(function(target)
        local fixture=target:dep("egp-test-gpui-quickjs")
        os.execv(fixture:targetfile(), {}, {curdir=fixture:targetdir()})
    end)
target_end()
