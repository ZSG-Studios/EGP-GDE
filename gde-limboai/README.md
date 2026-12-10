# LimboAI in Enhanced Godot Project

The `limboai/` checkout contains the upstream-native Godot extension and its licenses. Its current upstream revision is `267f061c97f3a3f49115fbac24847cf0323ffef1`.

The EGP xmake target `egp-addon-limboai` builds the upstream `limboai_init` entry point. It installs the extension manifest and C# helpers under `addons/gde_limboai` and the upstream task icons under `addons/limboai/icons`, where `LimboUtility` resolves them. The version header and compiled output live in the isolated xmake generated/build directory.

Run `xmake build -j32 egp-addon-limboai` from the configured workspace; select debug or release with `xmake f -m <mode>`. The project smoke scene is `res://tests/test_limboai.tscn`.

[Upstream license](limboai/LICENSE.md) · [Logo attribution](limboai/LOGO_LICENSE.md) · [Demo asset attribution](limboai/demo/LICENSE_ASSETS.md)
