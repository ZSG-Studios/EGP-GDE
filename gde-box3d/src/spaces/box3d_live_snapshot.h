#pragma once

#include "box3d/id.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct b3LiveSnapshot b3LiveSnapshot;

// In-process checkpoints. Only the original, unlocked world with matching topology can restore one.
b3LiveSnapshot* b3CaptureLiveSnapshot( b3WorldId id );
bool b3RestoreLiveSnapshot( b3WorldId id, const b3LiveSnapshot* snapshot );
void b3DestroyLiveSnapshot( b3LiveSnapshot* snapshot );

#ifdef __cplusplus
}
#endif
