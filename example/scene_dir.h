#pragma once

#include <string>

#include "microi_mpc/collision/scene_loader.h"

/// Cell directory for examples: --scene argument, then the site file, then
/// the in-tree assets default.
inline std::string exampleSceneDir(const std::string &scene_dir = {}, const std::string &assets_root = {})
{
    return microi_mpc::collision::SceneLoader::resolveSceneDir(scene_dir, assets_root);
}

inline const char *sceneDirHint()
{
    return "repo assets/ is the default; override with --scene or config/scene.local.json";
}
