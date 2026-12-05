#pragma once

#include "box3d_live_snapshot.h"
#include <godot_cpp/classes/ref_counted.hpp>

class Box3DPhysicsServer3D;

class Box3DSpaceSnapshot : public godot::RefCounted {
	GDCLASS(Box3DSpaceSnapshot, godot::RefCounted);
	friend class Box3DPhysicsServer3D;

	godot::RID space;
	b3LiveSnapshot *image = nullptr;

protected:
	static void _bind_methods() {}

public:
	~Box3DSpaceSnapshot() override { b3DestroyLiveSnapshot(image); }
};
