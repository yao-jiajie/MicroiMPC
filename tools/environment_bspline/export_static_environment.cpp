#include <microi_mpc/collision/scene_loader.h>
#include <mora/env_objects/mesh_object.h>
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    using microi_mpc::collision::SceneLoader;
    microi_mpc::collision::SceneLoaderOptions options;
    options.load_flange_tools = false;
    options.excluded_static_pieces = SceneLoader::defaultExcludedDevices();
    auto scene = SceneLoader::load(SceneLoader::resolveSceneDir(), 0, options);
    if (!scene) {
        std::cerr << scene.message << '\n';
        return 1;
    }
    nlohmann::json data{
        {"scene_dir", scene.value.scene_dir},
        {"piece_count", scene.value.num_static_pieces},
        {"static_device_ids", scene.value.static_device_ids},
        {"excluded_pieces", scene.value.excluded_pieces},
        {"objects", nlohmann::json::array()}};
    for (const auto& object : scene.value.env->GetAllObjects()) {
        if (object->GetName().rfind("obs/", 0) != 0) continue;
        const auto mesh = std::dynamic_pointer_cast<mora::MeshObject>(object);
        if (!mesh) {
            std::cerr << "Non-mesh static object\n";
            return 3;
        }
        const auto matrix = mesh->GetTransform().matrix();
        nlohmann::json transform = nlohmann::json::array();
        for (int row_index = 0; row_index < 4; ++row_index) {
            nlohmann::json row = nlohmann::json::array();
            for (int column = 0; column < 4; ++column) row.push_back(matrix(row_index, column));
            transform.push_back(row);
        }
        data["objects"].push_back({
            {"name", mesh->GetName()}, {"path", mesh->GetFilePath()},
            {"T_world_mesh", transform}, {"vertices", mesh->GetNumOfVertices()},
            {"triangles", mesh->GetNumOfTriangles()}, {"collidable", mesh->IsCollidable()}});
    }
    if (data["objects"].size() != scene.value.num_static_pieces) {
        std::cerr << "Snapshot count mismatch\n";
        return 4;
    }
    std::ofstream output(argv[1]);
    output << data.dump(2) << '\n';
    output.close();
    if (!output) {
        std::cerr << "Snapshot output failed\n";
        return 5;
    }
    std::cout << "Exported " << data["objects"].size() << " environment convex pieces\n";
}
