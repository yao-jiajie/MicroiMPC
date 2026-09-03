#pragma once

#include <string>

#include "microi_mpc/collision/scene_loader.h"

/// Cell directory for tests: the site file / in-tree assets. Empty means skip.
inline std::string testSceneDir() { return microi_mpc::collision::SceneLoader::resolveSceneDir(); }
