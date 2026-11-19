#include "experimental_bspline_provider.h"
#include "self_pair_key.h"
#include "caller_affinity.h"
#include "pose_jacobian.h"
#include "sphere_centers.h"

#include <fcntl.h>
#include <mora/env_objects/mesh_object.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <immintrin.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <fstream>
#include <map>
#include <mutex>
#include <numeric>
#include <optional>
#include <thread>
#include <time.h>
#include <pthread.h>
#include <sched.h>

#include "fused_bspline_query.h"
#include "shua_self_collision.h"
#include "query_batch_executor.h"
#include "owned_query_executor.h"
#include "query_thread_stats.h"
#include "selection_buffer.h"
#include "repeat_admission.h"
#include "self_motion_certificate.h"
#include "environment_motion_certificate.h"
#include "prediction_sampling.h"

namespace microi_mpc::experiment
{
    using Json = nlohmann::json;
    using Clock = std::chrono::steady_clock;
    namespace
    {
        double seconds(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }
        double threadCpuSeconds()
        {
            timespec value{};
            if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &value)) return 0;
            return value.tv_sec + value.tv_nsec * 1e-9;
        }
        Json read(const std::filesystem::path& p)
        {
            Json j;
            std::ifstream(p) >> j;
            return j;
        }
        struct Mapping
        {
            int fd = -1;
            std::size_t bytes = 0;
            const double* data = nullptr;
            Mapping(const std::filesystem::path& p, std::size_t count)
            {
                bytes = count * sizeof(double);
                if (std::filesystem::file_size(p) != bytes) throw std::runtime_error("mapped payload size mismatch");
                fd = open(p.c_str(), O_RDONLY);
                if (fd < 0) throw std::runtime_error("cannot open mapped payload");
                auto ptr = mmap(nullptr, bytes, PROT_READ, MAP_SHARED, fd, 0);
                if (ptr == MAP_FAILED)
                {
                    close(fd);
                    fd = -1;
                    throw std::runtime_error("cannot map payload");
                }
                data = static_cast<const double*>(ptr);
            }
            ~Mapping()
            {
                if (fd >= 0)
                {
                    munmap(const_cast<double*>(data), bytes);
                    close(fd);
                }
            }
        };
        struct Ball
        {
            int link;
            double radius;
            Eigen::Vector3d center;
            std::string key;
        };
    }  // namespace
    struct BsplineProvider::Impl
    {
        Json manifest, tile_meta;
        std::string robot_name;
        method05::Box bounds;
        method05::Point lower, upper;
        double h, shift, tolerance, guard;
        std::size_t nx, ny, tx, ty, tz;
        int tile_size;
        std::shared_ptr<method05::Field> field;
        std::shared_ptr<Mapping> tiles;
        std::shared_ptr<Mapping> tiled_coefficients;
        std::shared_ptr<std::vector<unsigned char>> cap_tiles;
        std::shared_ptr<method05::experiment::AffineFieldBounds> affine_bounds;
        method05::experiment::FusedWorkspace::TiledControls tiled_view;
        std::vector<Ball> balls;
        std::size_t fixed_base_spheres = 0;
        std::vector<Eigen::Vector3d> centers;
        std::vector<std::size_t> candidates;
        std::vector<std::size_t> required_scratch;
        std::vector<method05::Point> query_points;
        std::vector<double> augmented_radii;
        std::vector<std::int64_t> ids;
        method05::PrunedCache coarse_cache;
        std::array<std::vector<method05::Point>, 7> group_points;
        std::array<std::vector<double>, 7> group_radii;
        std::array<std::vector<std::int64_t>, 7> group_ids;
        std::array<method05::PrunedCache, 7> group_cache;
        std::array<method05::experiment::FusedWorkspace, 7> fused_workspace;
        method05::experiment::FusedWorkspace global_workspace;
        std::unique_ptr<method05::experiment::CellSupportCache> cell_supports;
        std::vector<std::array<method05::experiment::FusedWorkspace::TemporalCache, 7>> temporal_cache;
        std::size_t temporal_slot = 0;
        std::array<std::vector<std::size_t>, 7> order;
        int rows_per_link, self_capacity;
        double previous_safe = -1;
        bool filter, group_minima, reuse_kinematics, reuse_self_rows, use_shua, clearance_validation, fused_queries;
        bool candidate_linearization = false;
        double candidate_rows_below_m = -1;
        bool adaptive_candidate_linearization = false;
        std::uint64_t adaptive_row_choices = 0;
        bool fixed_selection, self_cache_admission, prefix_jacobians, borrow_jacobians, inplace_rows;
        bool compact_self_keys = false;
        bool prefix_ready = false;
        bool kinematics_only=false;
        bool batch_snapshot=false,snapshot_verified=false;
        mora::VectorOfSE3 light_poses;
        std::array<mora::Jacobian,7> prefix_jac;
        PoseJacobian pose_jacobian;
        bool pose_jacobians=false;
        SphereCenters vector_centers;
        bool vector_sphere_centers=false;
        bool relative_self_jacobians=false;
        bool environment_validation_bound=false, self_validation_bound=false;
        bool self_motion_certificate=false;
        SelfMotionCertificate local_self_motion;
        SelfMotionCertificate::Bodies self_motion_bodies;
        bool environment_motion_certificate=false;
        double field_gradient_bound=0;
        EnvironmentMotionCertificate local_environment_motion;
        RepeatAdmission admission;
        std::unique_ptr<ShuaSelfCollision> shua_self;
        const collision::CollisionQuery* self_source = nullptr;
        std::uint64_t self_revision = 0;
        collision::CollisionQuery::Config self_config;
        std::map<JointPosition, std::vector<cbf::CbfRow>> self_cache;
        std::string root;
        const mora::PlanEnvironment* verified_env = nullptr;
        struct Object
        {
            std::shared_ptr<mora::MeshObject> mesh;
            Eigen::Matrix4d transform;
        };
        std::vector<Object> objects;
        struct Stats
        {
            std::uint64_t queries = 0, considered = 0, pruned = 0, exact = 0, fallbacks = 0, refinements = 0,
                          original_retries = 0, reused_gradient = 0, reused_original_checks = 0, topk_values = 0,
                          topk_gradients = 0, max_environment_rows = 0, max_self_rows = 0, self_cache_hits = 0,
                          self_cache_misses = 0, validations = 0;
            std::uint64_t self_cache_admissions = 0, self_cache_bypasses = 0, sdk_jacobian_calls = 0;
            std::uint64_t self_motion_checks = 0, self_motion_hits = 0;
            std::uint64_t environment_motion_checks=0,environment_motion_links=0;
            double fk = 0, selection = 0, spatial = 0, self = 0, total = 0;
            double last_environment_lower = INFINITY;
        } stats;

        Impl(const Json& r, bool f, const Impl* shared = nullptr)
            : rows_per_link(r.value("rows_per_link", 3)),
              self_capacity(r.value("self_row_capacity", 12)),
              filter(f),
              group_minima(r.value("group_minima", false)),
              reuse_kinematics(r.value("reuse_kinematics", true)),
              reuse_self_rows(reuse_kinematics && r.value("reuse_self_rows", true)),
              use_shua(r.value("self_backend", std::string("shua")) == "shua"),
              clearance_validation(r.value("clearance_validation", true)),
              fused_queries(r.value("fused_queries", false)),
              fixed_selection(r.value("fixed_query_selection", false)),
              self_cache_admission(r.value("self_cache_admission", false)),
              prefix_jacobians(r.value("prefix_jacobians", false)),
              borrow_jacobians(r.value("borrow_jacobians",false)),
              inplace_rows(r.value("inplace_rows",false)),
              root(r.at("repo_root"))
        {
            candidate_rows_below_m=r.value("candidate_rows_below_m",-1.0);
            if(!std::isfinite(candidate_rows_below_m) ||
               (candidate_rows_below_m!=-1 && (candidate_rows_below_m<0 || candidate_rows_below_m>.03)))
                throw std::invalid_argument("candidate row threshold requires -1 (off) or 0..30 mm");
            environment_validation_bound=r.value("environment_validation_bound",false);
            self_validation_bound=r.value("self_validation_bound",false);
            if(environment_validation_bound && !fused_queries)
                throw std::invalid_argument("environment validation bound requires fused queries");
            if(self_validation_bound && (!use_shua || !r.value("shua_sphere_bounds",false)))
                throw std::invalid_argument("self validation bound requires SHUA sphere hierarchy");
            if (fixed_selection) required_scratch.reserve(3);
            if (self_cache_admission && (!reuse_self_rows || !use_shua))
                throw std::invalid_argument("self cache admission requires SHUA and enabled exact self row cache");
            if (prefix_jacobians && (!reuse_kinematics || !use_shua))
                throw std::invalid_argument("prefix Jacobians require SHUA and enabled kinematics reuse");
            if(borrow_jacobians && (!prefix_jacobians || !group_minima))
                throw std::invalid_argument("borrowed Jacobians require per-link rows and owned prefix Jacobians");
            kinematics_only=r.value("kinematics_only",false);
            pose_jacobians=r.value("pose_jacobians",false);
            vector_sphere_centers=r.value("vector_sphere_centers",false);
            relative_self_jacobians=r.value("relative_self_jacobians",false);
            if(relative_self_jacobians && (!use_shua || !prefix_jacobians))
                throw std::invalid_argument("relative self Jacobians require the private SHUA serial-chain configuration");
            if(vector_sphere_centers && (!group_minima || !method05::Field::simd_available()))
                throw std::invalid_argument("vector sphere centers require per-link groups and AVX2");
            if(pose_jacobians && (!kinematics_only || !prefix_jacobians))
                throw std::invalid_argument("pose Jacobians require the validated C12 pose/prefix configuration");
            if(kinematics_only && (!use_shua || !prefix_jacobians || !group_minima))
                throw std::invalid_argument("kinematics-only geometry requires the declared SHUA prefix model");
            self_motion_certificate=r.value("self_motion_certificate",false);
            compact_self_keys = r.value("compact_self_keys", false);
            if (compact_self_keys && !use_shua)
                throw std::invalid_argument("compact self keys require the fixed C12 SHUA pair inventory");
            environment_motion_certificate=r.value("environment_motion_certificate",false);
            if(environment_motion_certificate && (!fused_queries || !group_minima || !kinematics_only))
                throw std::invalid_argument("environment motion bounds require fused per-link static geometry");
            if(self_motion_certificate && (!use_shua || !group_minima || !kinematics_only))
                throw std::invalid_argument("self motion certificates require the static bare-C12 SHUA model");
            const int cell_capacity = r.value("cell_support_cache", 0);
            if (cell_capacity != 0)
            {
                if (!fused_queries || cell_capacity < 32 || cell_capacity > 1024 ||
                    (cell_capacity & (cell_capacity - 1)))
                    throw std::invalid_argument("cell support cache requires fused queries and a power of two in 32..1024");
                cell_supports = std::make_unique<method05::experiment::CellSupportCache>(cell_capacity);
            }
            if (prefix_jacobians)
                for (auto& j:prefix_jac) j = mora::Jacobian::Zero(6,6);
            const bool affine=r.value("environment_affine_bounds",false);
            for(const auto* key:{"environment_world_planes","environment_compact_keys","environment_direct_affine"})
                if(r.value(key,false)!=affine)throw std::invalid_argument("affine environment bounds require the complete world/compact/direct configuration");
            if(affine && (!fused_queries || !group_minima || !r.value("seeded_selection",false)))
                throw std::invalid_argument("affine environment bounds require fused per-link seeded queries");
            for(auto& workspace:fused_workspace) {
                workspace.cell_supports = cell_supports.get();
                workspace.dense_evaluation=r.value("dense_field_evaluation",false);
                workspace.vector_gradient=r.value("vector_field_gradient",false);
                workspace.vector_weights=r.value("vector_field_weights",false);
                workspace.prefetch_supports=r.value("prefetch_supports",false);
                workspace.aligned_support_rows=r.value("aligned_support_rows",false);
                workspace.compact_keys=affine;workspace.detail_timing=r.value("field_detail_timing",true);
                workspace.reuse_supports=r.value("reuse_supports",false);
                workspace.seeded_selection=r.value("seeded_selection",false);
                workspace.witness_seed=r.value("environment_witness_seed",false);
                workspace.single_minimum_seed=r.value("single_minimum_seed",false);
                workspace.vector_supports=r.value("vector_supports",false);
                workspace.prefetch_bounds=r.value("prefetch_bounds",false);
                workspace.lazy_supports=r.value("lazy_supports",false);
            }
            global_workspace.cell_supports = cell_supports.get();
            global_workspace.dense_evaluation=r.value("dense_field_evaluation",false);
            global_workspace.vector_gradient=r.value("vector_field_gradient",false);
            global_workspace.vector_weights=r.value("vector_field_weights",false);
            global_workspace.prefetch_supports=r.value("prefetch_supports",false);
            global_workspace.aligned_support_rows=r.value("aligned_support_rows",false);
            global_workspace.compact_keys=affine;global_workspace.detail_timing=r.value("field_detail_timing",true);
            global_workspace.ordered_minimum=r.value("environment_ordered_minimum",false);
            global_workspace.witness_seed=r.value("environment_witness_seed",false);
            global_workspace.single_minimum_seed=r.value("single_minimum_seed",false);
            if(global_workspace.ordered_minimum)global_workspace.seeded_selection=r.value("seeded_selection",false);
            global_workspace.vector_supports=r.value("vector_supports",false);
            global_workspace.prefetch_bounds=r.value("prefetch_bounds",false);
            global_workspace.lazy_supports=r.value("lazy_supports",false);
            if (r.value("temporal_bounds", false))
            {
                int horizon = 1;
                for (int value : r.at("horizons").get<std::vector<int>>()) horizon = std::max(horizon, value);
                if (horizon > 1024) throw std::invalid_argument("temporal cache horizon exceeds capacity");
                temporal_cache.resize(4 * horizon);
            }
            if (r.value("self_backend", std::string("shua")) != "shua" &&
                r.value("self_backend", std::string("shua")) != "mora")
                throw std::invalid_argument("self_backend must be shua or mora");
            if (rows_per_link < 1 || rows_per_link > 3 || self_capacity < 1)
                throw std::invalid_argument("require 1..3 environment rows per link and positive self capacity");
            manifest = read(r.at("manifest").get<std::string>());
            const auto directory = std::filesystem::path(root) / manifest.at("cache_directory").get<std::string>();
            const auto meta = read(directory / "field.json");
            if (!meta.at("complete").get<bool>() || meta.at("field_kind") != "static_signed_distance_bspline" ||
                meta.at("interpolation_correction_m") != 0 || meta.at("cover_radius_m") != 0)
                throw std::runtime_error("expected raw signed coefficients");
            h = meta.at("resolution_m");
            shift = r.value("field_shift_m", 0.0001);
            if (!std::isfinite(shift) || shift < 0)
                throw std::invalid_argument("field_shift_m must be finite and nonnegative");
            tolerance = r.value("tolerance_m", 1e-5);
            bounds = {meta.at("control_lower").get<method05::Key>(),
                      meta.at("control_upper_exclusive").get<method05::Key>()};
            lower = manifest.at("query_lower_m").get<method05::Point>();
            upper = manifest.at("query_upper_m").get<method05::Point>();
            if(self_motion_certificate)
                for(int d=0;d<3;++d)
                    if(!std::isfinite(lower[d]) || !std::isfinite(upper[d]) || lower[d]<-2 || upper[d]>2)
                        throw std::invalid_argument("self motion bounds require the field domain within +/-2 m");
            nx = bounds.upper[0] - bounds.lower[0];
            ny = bounds.upper[1] - bounds.lower[1];
            field = shared ? shared->field
                           : std::make_shared<method05::Field>(method05::Policy(h, meta.at("cap_m"), true), bounds,
                                                               directory / "controls.float64.bin");
            const auto& b = field->prepare_query_bounds(1);
            guard = b.arithmetic_guard;
            if(environment_motion_certificate)
            {
                double squared=0;
                for(int d=0;d<3;++d)
                {
                    const double value=b.adjacent_difference[d]/h;
                    if(!std::isfinite(value) || value<0)
                        throw std::invalid_argument("nonfinite field coefficient gradient bound");
                    squared+=value*value;
                }
                field_gradient_bound=std::sqrt(squared)*(1+1e-12)+1e-12;
            }
            if(r.contains("tiled_controls"))
            {
                if(!fused_queries || !r.value("vector_supports",false) || !method05::Field::simd_available())
                    throw std::invalid_argument("tiled controls require fused AVX2 vector supports");
                const std::filesystem::path path=r.at("tiled_controls").get<std::string>();
                const auto m=read(path);
                if(m.at("schema")!="microimpc-tiled-controls-v1" || m.at("source_data_sha256")!=manifest.at("control_data_sha256") ||
                   m.at("source_metadata_sha256")!=manifest.at("field_metadata_sha256") || !m.at("bitwise_round_trip").get<bool>() ||
                   m.at("tile_size")!=8 || m.at("verified_controls")!=meta.at("control_count") ||
                   m.at("control_lower")!=meta.at("control_lower") || m.at("control_upper_exclusive")!=meta.at("control_upper_exclusive"))
                    throw std::invalid_argument("foreign or unverified tiled controls");
                const std::size_t bx=(nx+7)/8,by=(ny+7)/8,bz=(bounds.upper[2]-bounds.lower[2]+7)/8;
                const std::size_t count=bx*by*bz*512;
                if(count>=std::size_t{1}<<31 || m.at("blocks_xyz")!=Json::array({bx,by,bz}) || m.at("data_bytes")!=count*sizeof(double))
                    throw std::invalid_argument("invalid tiled control shape");
                tiled_coefficients=shared ? shared->tiled_coefficients : std::make_shared<Mapping>(path.parent_path()/m.at("data_file").get<std::string>(),count);
                tiled_view={tiled_coefficients->data,bx,by};
                if(r.value("uniform_cap_tiles",false))
                {
                    cap_tiles=shared?shared->cap_tiles:std::make_shared<std::vector<unsigned char>>(count/512,1);
                    const double cap=meta.at("cap_m");
                    if(!shared)for(std::size_t i=0;i<count;++i)if(tiled_coefficients->data[i]!=cap)(*cap_tiles)[i/512]=0;
                    tiled_view.cap_tiles=cap_tiles->data();
                    for(auto& w:fused_workspace)w.cap_value=cap;global_workspace.cap_value=cap;
                }

                if(r.value("environment_affine_bounds",false))
                {
                    affine_bounds=shared?shared->affine_bounds:std::make_shared<method05::experiment::AffineFieldBounds>(
                        method05::experiment::buildAffineFieldBounds(tiled_view.data,bx,by,tiled_view.cap_tiles,bounds,meta.at("cap_m"),guard,h));
                    for(auto& w:fused_workspace)w.affine=affine_bounds.get();global_workspace.affine=affine_bounds.get();

                }
                for(auto& w:fused_workspace)w.tiled=&tiled_view;
                global_workspace.tiled=&tiled_view;
            }
            tile_meta = read(r.at("tile_metadata").get<std::string>());
            if (tile_meta.at("control_data_sha256") != manifest.at("control_data_sha256") ||
                tile_meta.at("field_metadata_sha256") != manifest.at("field_metadata_sha256"))
                throw std::runtime_error("foreign field tile bounds");
            tile_size = tile_meta.at("tile_size_controls");
            auto shape = tile_meta.at("dimensions_xyz").get<std::array<std::size_t, 3>>();
            tx = shape[0];
            ty = shape[1];
            tz = shape[2];
            if (tile_size <= 0 || tx != (nx - 3 + tile_size - 1) / tile_size ||
                ty != (ny - 3 + tile_size - 1) / tile_size ||
                tz != std::size_t(bounds.upper[2] - bounds.lower[2] - 3 + tile_size - 1) / tile_size)
                throw std::runtime_error("invalid tile dimensions");
            tiles = shared ? shared->tiles
                           : std::make_shared<Mapping>(
                                 std::filesystem::path(r.at("tile_metadata").get<std::string>()).parent_path() /
                                     tile_meta.at("data_file").get<std::string>(),
                                 tx * ty * tz * 4);
            const auto model = read(std::filesystem::path(root) / manifest.at("sphere_model").get<std::string>());
            robot_name = model.at("robot").get<std::string>();
            if (use_shua) shua_self = std::make_unique<ShuaSelfCollision>(model, r.value("shared_shua", true),
                                                                       r.value("shua_minimum_kernel",false),r.value("shua_paired_bounds",false),
                                                                       r.value("shua_scalar_refit",false),
                                                                       r.value("shua_sah_bvh",false),r.value("shua_sphere_bounds",false));
            if(shua_self)shua_self->sphere_bounds.tight=r.value("shua_tight_spheres",false);
            if(shua_self)shua_self->sphere_bounds.near_first=r.value("shua_near_first",false);
            if(shua_self)shua_self->sphere_bounds.lazy_world=r.value("shua_lazy_world",false);
            if(shua_self)shua_self->fused_centers=r.value("shua_fused_centers",false);
            if (model.at("sphere_count") != manifest.at("sphere_count"))
                throw std::runtime_error("sphere model count disagrees with the binding manifest");
            std::array<bool, 7> seen_links{};
            for (const auto& body : model.at("bodies"))
            {
                const auto name = body.at("id").get<std::string>();
                if (name == "base_link")
                {
                    if (seen_links[0]) throw std::runtime_error("duplicate fixed sphere body");
                    seen_links[0] = true;
                    fixed_base_spheres = body.at("spheres").size();
                    continue;  // MORA treats the fixed base as passive environment geometry.
                }
                if (name.size() != 5 || name.substr(0, 4) != "link")
                    throw std::runtime_error("unsupported sphere body");
                const int link = std::stoi(name.substr(4));
                if (link < 1 || link > 6 || seen_links[link]) throw std::runtime_error("unsupported sphere body");
                seen_links[link] = true;
                for (const auto& ball : body.at("spheres"))
                {
                    const auto c = ball.at("center_m").get<std::array<double, 3>>();
                    balls.push_back({link, ball.at("radius_m"), Eigen::Vector3d(c[0], c[1], c[2]),
                                     "sphere/" + std::to_string(ball.at("id").get<int>())});
                }
            }
            if (!std::all_of(seen_links.begin(), seen_links.end(), [](bool x) { return x; }) ||
                balls.size() + fixed_base_spheres != model.at("sphere_count").get<std::size_t>() ||
                balls.size() != manifest.at("moving_sphere_count").get<std::size_t>() ||
                fixed_base_spheres != manifest.at("fixed_base_spheres").get<std::size_t>())
                throw std::runtime_error("sphere body inventory disagrees with the binding manifest");
            centers.resize(balls.size());
            if(self_motion_certificate || environment_motion_certificate)
                for(int link=1;link<7;++link)
                {
                    Eigen::Vector3d lo=Eigen::Vector3d::Constant(INFINITY),hi=-lo;
                    for(const auto& ball:balls)if(ball.link==link)
                    {
                        lo=lo.cwiseMin(ball.center);hi=hi.cwiseMax(ball.center);
                    }
                    auto& body=self_motion_bodies[link];
                    body.center=(lo+hi)/2;
                    for(const auto& ball:balls)if(ball.link==link)
                        body.radius=std::max(body.radius,(ball.center-body.center).norm());
                    body.radius+=1e-12; // outward reserve for the center enclosure
                }
            candidates.reserve(balls.size());
            query_points.resize(balls.size());
            augmented_radii.resize(balls.size());
            for (std::size_t i = 0; i < balls.size(); ++i)
            {
                ids.push_back(i);
                const int link = balls[i].link;
                if(vector_sphere_centers) vector_centers.add(link,balls[i].center);
                group_points[link].push_back({});
                group_radii[link].push_back(0);
                group_ids[link].push_back(i);
            }
            for (int link = 1; link <= 6; ++link)
            {
                order[link].resize(group_ids[link].size());
                std::iota(order[link].begin(), order[link].end(), 0);
            }
            for (auto& slot : temporal_cache)
                for (int link = 0; link <= 6; ++link)
                {
                    const std::size_t size = link == 0 ? balls.size() : group_ids[link].size();
                    slot[link].points.resize(size);
                    slot[link].radii.resize(size);
                    slot[link].lower.resize(size);
                }
        }

        Result<const mora::Jacobian*> sharedJacobian(collision::CollisionQuery& query,
                                                    const JointPosition& q,int link,
                                                    const std::array<mora::SE3,7>& poses)
        {
            if (!prefix_jacobians) return query.worldOriginJacobian(q,link);
            if (!prefix_ready)
            {
                const mora::Vector3 zero = mora::Vector3::Zero();
                if (!pose_jacobians || !pose_jacobian.ready())
                {
                    mora::JointArray mq(6);
                    for (int j=0;j<6;++j) mq[j] = q[j];
                    prefix_jac[6] = query.scene().robot->ComputeJacobian(mq,6,&zero);
                    ++stats.sdk_jacobian_calls;
                    if (pose_jacobians) pose_jacobian.calibrate(poses,prefix_jac[6]);
                }
                else pose_jacobian.evaluate(poses,prefix_jac[6]);
                if (prefix_jac[6].rows()!=6 || prefix_jac[6].cols()!=6 || !prefix_jac[6].allFinite())
                    return Result<const mora::Jacobian*>::failure(ErrorCode::kModelError,"invalid prefix Jacobian");
                // Space screw columns of a rigid open serial chain are shared
                // by each downstream link. All maps use the same world origin.
                if(!(pose_jacobians && relative_self_jacobians))for (int body=1;body<6;++body)
                {
                    prefix_jac[body].setZero();
                    prefix_jac[body].leftCols(body) = prefix_jac[6].leftCols(body);
                }
                prefix_ready = true;
            }
            return Result<const mora::Jacobian*>::success(&prefix_jac[
                pose_jacobians && relative_self_jacobians ? 6 : link]);
        }



        Result<int> selfRows(collision::CollisionQuery& query, const JointPosition& q,
                             const std::array<mora::SE3, 7>& poses, std::vector<cbf::CbfRow>& rows,
                             SelfMotionCertificate* motion_cache = nullptr)
        {
            const auto& c = query.config();
            if (self_source != &query || self_revision != query.geometryRevision() ||
                self_config.self_activation_distance_m != c.self_activation_distance_m ||
                self_config.include_self_collision != c.include_self_collision || self_config.max_rows != c.max_rows ||
                self_config.max_rows_per_group != c.max_rows_per_group ||
                self_config.min_gradient_norm != c.min_gradient_norm ||
                self_config.witness_hysteresis_m != c.witness_hysteresis_m)
            {
                self_cache.clear();
                admission.clear();
                self_source = &query;
                self_revision = query.geometryRevision();
                self_config = c;
            }
            // verify() has checked the fixed model, identity robot frames and
            // static snapshot. Only an exactly identical joint array may hit.
            if (reuse_self_rows && !query.coverageTruncated())
                if (const auto cached = self_cache.find(q); cached != self_cache.end())
                {
                    rows = cached->second;
                    ++stats.self_cache_hits;
                    return Result<int>::success(static_cast<int>(rows.size()));
                }
            ++stats.self_cache_misses;
            const bool store = !self_cache_admission || admission.admit(q);
            Result<int> result;
            if (use_shua)
            {
                if (!c.include_self_collision)
                    return Result<int>::failure(ErrorCode::kInvalidArgument, "SHUA requires enabled self collision");
                shua_self->initialize(query.scene());
                if (shua_self->pairCount() > static_cast<std::size_t>(self_capacity))
                    return Result<int>::failure(ErrorCode::kModelError,
                                                "SHUA link-pair count exceeds self row capacity");
                const auto& witnesses = shua_self->query(poses, shua_self->sharesGeometry() ? &centers : nullptr);
                if(motion_cache)motion_cache->remember(poses,witnesses,constants::kSelfCollisionSafeDistanceM);
                std::array<mora::Jacobian, 7> jacobians;
                std::array<const mora::Jacobian*,7> jacobian_views{};
                std::array<bool, 7> valid{};
                rows.clear();
                const mora::Vector3 zero = mora::Vector3::Zero();
                mora::JointArray mq;
                if(!relative_self_jacobians)
                {
                    mq.resize(6);
                    for (int j = 0; j < 6; ++j) mq[j] = q[j];
                }
                for (const auto& witness : witnesses)
                {
                    std::optional<cbf::CbfRow> temporary;
                    if(!inplace_rows)temporary.emplace();
                    auto& row=inplace_rows ? rows.emplace_back() : *temporary;
                    row.h = witness.distance - constants::kSelfCollisionSafeDistanceM;
                    row.pair_key = selfPairKey(witness.link_a, witness.link_b, compact_self_keys);
                    row.link_index = witness.link_b;
                    row.is_self_collision = true;
                    if(relative_self_jacobians)
                    {
                        auto shared=sharedJacobian(query,q,witness.link_b,poses);
                        if(!shared) return Result<int>::failure(shared.code,shared.message);
                        const auto gradient=relativeSelfGradient(witness.normal,witness.center_b,*shared.value,
                                                                 witness.link_a,witness.link_b);
                        for(int j=0;j<6;++j) row.grad[j]=gradient[j];
                    }
                    else for (int side = 0; side < 2; ++side)
                    {
                        const int link = side ? witness.link_b : witness.link_a;
                        if (link == 0) continue;
                        if (!valid[link])
                        {
                            if (reuse_kinematics)
                            {
                                auto shared = sharedJacobian(query, q, link, poses);
                                if (!shared) return Result<int>::failure(shared.code, shared.message);
                                if(borrow_jacobians)jacobian_views[link]=shared.value;
                                else jacobians[link] = *shared.value;
                            }
                            else
                                jacobians[link] = query.scene().robot->ComputeJacobian(mq, link, &zero);
                            valid[link] = true;
                        }
                        const auto& center = side ? witness.center_b : witness.center_a;
                        const double sign = side ? -1. : 1.;
                        const auto& jacobian=borrow_jacobians ? *jacobian_views[link] : jacobians[link];
                        for (int j = 0; j < 6; ++j)
                            row.grad[j] += sign * witness.normal.dot(jacobian.block<3, 1>(3, j) +
                                                                     jacobian.block<3, 1>(0, j).cross(center));
                    }
                    row.active = cbf::gradientNormSq(row) > 1e-20;
                    if(!inplace_rows)rows.push_back(std::move(row));
                }
                result = Result<int>::success(static_cast<int>(rows.size()));
            }
            else
                result = query.queryCbfRows(q, rows, false, collision::QueryScope::kSelfOnly);
            if (!result || query.coverageTruncated()) return result;
            if(!relative_self_jacobians) canonicalSelfRows(rows);
            if (reuse_self_rows && store)
            {
                if (self_cache.size() >= 128) self_cache.erase(self_cache.begin());
                self_cache.emplace(q, rows);
                ++stats.self_cache_admissions;
            }
            else if (reuse_self_rows)
                ++stats.self_cache_bypasses;
            return result;
        }

        Result<void> verify(const collision::Scene& scene)
        {
            if (scene.robots.size() != 1 || !scene.robot ||
                (robot_name != "Agilebot_GBT_C12A" && robot_name != "Agilebot_GBT_C12B") ||
                scene.robot->GetRobotName() != robot_name ||
                scene.robot->GetDOF() != 6 || !scene.flange_tools.empty() ||
                !scene.dynamic_devices.empty() || scene.drives_all_arms || scene.num_static_pieces != 56 ||
                !scene.robot->GetBaseTransform().matrix().isApprox(Eigen::Matrix4d::Identity(), 1e-12) ||
                !scene.robot->GetUserFrame().matrix().isApprox(Eigen::Matrix4d::Identity(), 1e-12))
                return Result<void>::failure(
                    ErrorCode::kInvalidArgument,
                    "sphere-field trial requires the matching bare C12A/C12B model, identity frames and static snapshot");
            if (verified_env != scene.env.get())
            {
                objects.clear();
                const auto loaded = scene.env->GetAllObjects();
                for (const auto& item : manifest.at("objects"))
                {
                    auto it = std::find_if(loaded.begin(), loaded.end(),
                                           [&](const auto& p) { return p->GetName() == item.at("name"); });
                    if (it == loaded.end())
                        return Result<void>::failure(ErrorCode::kModelError, "snapshot object missing");
                    auto mesh = std::dynamic_pointer_cast<mora::MeshObject>(*it);
                    if (!mesh || std::filesystem::weakly_canonical(mesh->GetFilePath()) !=
                                     std::filesystem::weakly_canonical(std::filesystem::path(root) /
                                                                       item.at("mesh").get<std::string>()))
                        return Result<void>::failure(ErrorCode::kModelError, "snapshot mesh mismatch");
                    Eigen::Matrix4d t;
                    for (int a = 0; a < 4; ++a)
                        for (int b = 0; b < 4; ++b) t(a, b) = item.at("T_world_mesh")[a][b];
                    objects.push_back({mesh, t});
                }
                verified_env = scene.env.get();
            }
            for (const auto& o : objects)
                if (!o.mesh->GetTransform().matrix().isApprox(o.transform, 1e-12) || !o.mesh->IsCollidable())
                    return Result<void>::failure(ErrorCode::kModelError, "static field snapshot changed");
            return Result<void>::success();
        }

        static void canonicalSelfRows(std::vector<cbf::CbfRow>& rows)
        {
            // Single-arm worker clones have different SDK instance ids. The
            // modeled link/piece pair must retain one identity across workers.
            for (auto& row : rows)
                if (row.is_self_collision)
                {
                    std::size_t at = 0;
                    while ((at = row.pair_key.find("/robot", at)) != std::string::npos)
                    {
                        auto end = at + 6;
                        while (end < row.pair_key.size() && row.pair_key[end] >= '0' && row.pair_key[end] <= '9') ++end;
                        if (end > at + 6 && end < row.pair_key.size() && row.pair_key[end] == '/')
                            row.pair_key.erase(at + 6, end - at - 6);
                        at += 7;
                    }
                }
        }

        Result<double> query(collision::CollisionQuery& original, const JointPosition& q, const JointPosition& radius,
                             std::vector<cbf::CbfRow>& rows, bool clearance_only = false,
                             const std::vector<std::string>* required_pairs = nullptr, double clearance_reduction = 0,
                             SelfMotionCertificate* shared_self_motion = nullptr,
                             EnvironmentMotionCertificate* shared_environment_motion = nullptr)
        {
            if (!std::isfinite(clearance_reduction) || clearance_reduction < 0 ||
                clearance_reduction > original.config().safe_distance_m)
                return Result<double>::failure(ErrorCode::kInvalidArgument, "invalid scheduled environment clearance");
            ++stats.queries;
            prefix_ready = false;
            if (clearance_only) ++stats.validations;
            if(!batch_snapshot || !snapshot_verified)
            {
                if (auto valid = verify(original.scene()); !valid)return Result<double>::failure(valid.code, valid.message);
                snapshot_verified=true;
            }
            if (required_pairs)
                for (const auto& key : *required_pairs)
                    if (std::none_of(balls.begin(), balls.end(), [&](const auto& ball) { return ball.key == key; }))
                        return Result<double>::failure(ErrorCode::kModelError, "unknown required sphere identity");
            mora::JointArray mq(6);
            for (int j = 0; j < 6; ++j)
            {
                if (!std::isfinite(q[j]) || !std::isfinite(radius[j]) || radius[j] < 0)
                    return Result<double>::failure(ErrorCode::kInvalidArgument, "invalid sphere query position/radius");
                mq[j] = q[j];
            }
            const auto begin = Clock::now();
            if (auto enabled = original.enableKinematicsReuse(reuse_kinematics); !enabled)
                return Result<double>::failure(enabled.code, enabled.message);
            if (reuse_kinematics && !kinematics_only)
                if (auto placed = original.setJointPosition(q); !placed)
                    return Result<double>::failure(placed.code, placed.message);
            std::array<mora::SE3, 7> poses;
            if(kinematics_only)
            {
                light_poses.clear();
                original.scene().robot->ComputeLinkPose(mq,&light_poses);
                if(light_poses.size()!=7)return Result<double>::failure(ErrorCode::kModelError,"MORA link pose inventory mismatch");
                for(int link=0;link<7;++link){poses[link]=light_poses[link];if(!poses[link].matrix().allFinite())return Result<double>::failure(ErrorCode::kModelError,"nonfinite MORA link pose");}
            }
            mora::Jacobian jac[7];
            const mora::Jacobian* jac_views[7]{};
            const mora::Vector3 zero = mora::Vector3::Zero();
            if (use_shua && !kinematics_only)
            {
                if (reuse_kinematics)
                {
                    auto base = original.linkPose(q, 0);
                    if (!base) return Result<double>::failure(base.code, base.message);
                    poses[0] = base.value;
                }
                else
                    poses[0] = original.scene().robot->ComputeFK(mq, 0);
            }
            for (int link = 1; link <= 6; ++link)
            {
                if(kinematics_only)continue;
                if (reuse_kinematics)
                {
                    auto pose = original.linkPose(q, link);
                    if (!pose) return Result<double>::failure(pose.code, pose.message);
                    poses[link] = pose.value;
                }
                else
                    poses[link] = original.scene().robot->ComputeFK(mq, link);
                if (!group_minima && !reuse_kinematics)
                    jac[link] = original.scene().robot->ComputeJacobian(mq, link, &zero);
            }
            bool outside = false;
            std::array<std::size_t, 7> group_cursor{};
            Eigen::Vector3d body_low[7], body_high[7];
            for (int link = 1; link <= 6; ++link)
            {
                body_low[link].setConstant(INFINITY);
                body_high[link].setConstant(-INFINITY);
            }
            if(vector_sphere_centers)
                outside=vector_centers.evaluate(poses,group_ids,centers,query_points,group_points,lower,upper,
                                                !clearance_only || environment_motion_certificate);
            else for (std::size_t i = 0; i < balls.size(); ++i)
            {
                const auto& b = balls[i];
                const auto p = (poses[b.link] * b.center).eval();
                centers[i] = p;
                query_points[i] = {p[0], p[1], p[2]};
                group_points[b.link][group_cursor[b.link]++] = query_points[i];
                if (!group_minima)
                {
                    body_low[b.link] = body_low[b.link].cwiseMin(p);
                    body_high[b.link] = body_high[b.link].cwiseMax(p);
                }
                for (int a = 0; a < 3; ++a) outside |= p[a] < lower[a] || p[a] > upper[a];
            }
            stats.fk += seconds(begin);
            if (outside)
            {
                ++stats.fallbacks;
                rows.clear();
                return Result<double>::failure(ErrorCode::kInvalidArgument,
                                               "sphere center outside audited B-spline query domain");
            }
            const double safe = original.config().safe_distance_m - clearance_reduction;
            if (safe != previous_safe)
            {
                for (std::size_t i = 0; i < balls.size(); ++i)
                {
                    const double required = balls[i].radius + safe;
                    // This is a positive-clearance threshold, not a claim that
                    // B-shift is a distance lower bound throughout the field.
                    // The 1 um reserve is an engineering allowance, not an
                    // interval certificate for the coefficient/evaluation error.
                    const double ideal_extra = std::hypot(required, h) - required;
                    if (!(required > 0) || shift < ideal_extra + 1e-6 || field->policy().cap <= required + shift)
                        return Result<double>::failure(
                            ErrorCode::kInvalidArgument,
                            "field shift/cap does not cover the positive-clearance threshold");
                    augmented_radii[i] = balls[i].radius + shift + safe;
                }
                for (int link = 1; link <= 6; ++link)
                    for (std::size_t i = 0; i < group_ids[link].size(); ++i)
                        group_radii[link][i] = augmented_radii[group_ids[link][i]];
                previous_safe = safe;
            }
            if (!temporal_cache.empty())
            {
                auto& slot = temporal_cache[temporal_slot % temporal_cache.size()];
                global_workspace.temporal = &slot[0];
                for (int link = 1; link <= 6; ++link) fused_workspace[link].temporal = &slot[link];
            }
            if (clearance_only)
            {
                rows.clear();
                if (!use_shua || !original.config().include_self_collision)
                    return Result<double>::failure(ErrorCode::kInvalidArgument,
                                                   "clearance-only trial requires SHUA self collision");
                const auto self_begin = Clock::now();
                shua_self->initialize(original.scene());
                if (shua_self->pairCount() > static_cast<std::size_t>(self_capacity))
                    return Result<double>::failure(ErrorCode::kModelError, "SHUA pair count exceeds capacity");
                std::optional<double> motion_lower;
                if(self_motion_certificate)
                {
                    ++stats.self_motion_checks;
                    auto& cache=shared_self_motion ? *shared_self_motion : local_self_motion;
                    motion_lower=cache.lower(poses,self_motion_bodies);
                }
                // The extra positive reserve also separates this shortcut
                // from FP32 witness changes near the existing numeric gate.
                const bool motion_clear=motion_lower &&
                    *motion_lower>2*ShuaSelfCollision::kDistanceGuardM+1e-6;
                if(motion_clear)++stats.self_motion_hits;
                const double self_min = motion_clear ? *motion_lower :
                    shua_self->minimum(poses, shua_self->sharesGeometry() ? &centers : nullptr,
                                       self_validation_bound) - constants::kSelfCollisionSafeDistanceM;
                stats.self += seconds(self_begin);
                const auto environment_begin = Clock::now();
                std::optional<std::array<double,7>> motion_environment;
                if(environment_motion_certificate)
                {
                    ++stats.environment_motion_checks;
                    auto& cache=shared_environment_motion ? *shared_environment_motion : local_environment_motion;
                    motion_environment=cache.lower(poses,self_motion_bodies,field_gradient_bound,safe,1e-9+8*guard);
                }
                int clear_links=0;
                if(motion_environment)
                    for(int link=1;link<7;++link)clear_links+=(*motion_environment)[link]>2*tolerance+1e-6;
                // Per-link dispatch is worthwhile only if most links can be
                // bounded. Otherwise keep the original single global query.
                const bool link_validation=clear_links>=3;
                std::array<method05::Minimum,7> fresh_links;
                std::array<bool,7> evaluated{};
                double environment_min=INFINITY;
                if(link_validation)
                {
                    for(int link=1;link<7;++link)
                    {
                        if((*motion_environment)[link]>2*tolerance+1e-6)
                        {
                            ++stats.environment_motion_links;
                            environment_min=std::min(environment_min,(*motion_environment)[link]+guard);
                        }
                        else
                        {
                            fresh_links[link]=method05::experiment::valueMinimum(*field,group_points[link],group_radii[link],
                                group_ids[link],group_cache[link],&fused_workspace[link]);
                            evaluated[link]=true;
                            environment_min=std::min(environment_min,fresh_links[link].clearance);
                        }
                    }
                }
                else environment_min = environment_validation_bound
                    ? method05::experiment::validationClearance(*field,query_points,augmented_radii,ids,
                                                               coarse_cache,global_workspace,guard+1e-6)
                    : (fused_queries
                        ? method05::experiment::valueMinimum(*field, query_points, augmented_radii,
                                                            ids, coarse_cache, &global_workspace)
                        : method05::minimum_pruned_fast(*field, query_points, augmented_radii, ids,
                                                       coarse_cache, true, true, false)).clearance;
                stats.considered += balls.size();
                stats.last_environment_lower = environment_min - guard;
                // Only rejected candidates need identities. Keep the common
                // feasible check as one complete global reduction, without J.
                if (stats.last_environment_lower < -tolerance)
                {
                    if(vector_sphere_centers)
                        for(int link=1;link<=6;++link)
                            for(std::size_t i=0;i<group_ids[link].size();++i)
                                group_points[link][i]=query_points[group_ids[link][i]];
                    for (int link = 1; link <= 6; ++link)
                    {
                        if(link_validation && !evaluated[link])continue;
                        const auto witness =
                            evaluated[link] ? fresh_links[link] : fused_queries
                                ? method05::experiment::valueMinimum(*field, group_points[link], group_radii[link],
                                                                     group_ids[link], group_cache[link],
                                                                     &fused_workspace[link])
                                : method05::minimum_pruned_fast(*field, group_points[link], group_radii[link],
                                                                group_ids[link], group_cache[link], true, true, false);
                        if (witness.clearance - guard >= -tolerance) continue;
                        cbf::CbfRow row;
                        row.h = witness.clearance - guard;
                        row.pair_key = balls[group_ids[link][witness.index]].key;
                        row.link_index = link;
                        row.active = true;  // identity only; re-query before any QP
                        rows.push_back(std::move(row));
                    }
                }
                stats.selection += seconds(environment_begin);
                return Result<double>::success(std::min(self_min, stats.last_environment_lower));
            }
            if (group_minima)
            {
                const auto self_begin = Clock::now();
                auto self = selfRows(original, q, poses, rows,
                    self_motion_certificate ? (shared_self_motion ? shared_self_motion : &local_self_motion) : nullptr);
                stats.self += seconds(self_begin);
                if (!self) return Result<double>::failure(self.code, self.message);
                if(!use_shua) canonicalSelfRows(rows);
                if (original.coverageTruncated())
                    return Result<double>::failure(ErrorCode::kModelError, "self-collision query truncated");
                stats.max_self_rows = std::max(stats.max_self_rows, static_cast<std::uint64_t>(rows.size()));
                if (rows_per_link > 1 && rows.size() > static_cast<std::size_t>(self_capacity))
                    return Result<double>::failure(ErrorCode::kModelError, "self-collision row budget exceeded");
                double minimum = INFINITY;
                for (const auto& row : rows) minimum = std::min(minimum, row.h);
                stats.last_environment_lower = INFINITY;
                std::array<double,7> environment_h{};
                const auto selection = Clock::now();
                for (int link = 1; link <= 6; ++link)
                {
                    method05::experiment::NearestResult fused;
                    method05::Minimum closest;
                    SelectionBuffer best(fixed_selection);
                    if (fused_queries)
                    {
                        std::vector<std::size_t> local_required;
                        auto& required = fixed_selection ? required_scratch : local_required;
                        required.clear();
                        if (required_pairs)
                            for (const auto& key : *required_pairs)
                                for (std::size_t i = 0; i < group_ids[link].size(); ++i)
                                    if (balls[group_ids[link][i]].key == key &&
                                        std::find(required.begin(), required.end(), i) == required.end())
                                        required.push_back(i);
                        if (required.size() > static_cast<std::size_t>(rows_per_link))
                            return Result<double>::failure(
                                ErrorCode::kInfeasible,
                                "required environment working set exceeds per-link row capacity");
                        fused = method05::experiment::nearest(*field, group_points[link], group_radii[link],
                                                              group_ids[link], group_cache[link], fused_workspace[link],
                                                              rows_per_link, required);
                        closest = fused.minimum;
                        for (std::size_t i = 0; i < fused.size; ++i)
                            best.emplace_back(fused.selected[i].clearance, fused.selected[i].index);
                    }
                    else
                    {
                        closest = method05::minimum_pruned_fast(*field, group_points[link], group_radii[link],
                                                                group_ids[link], group_cache[link], true, true, false);
                        best.emplace_back(closest.clearance, closest.index);
                    }
                    stats.considered += group_points[link].size();
                    stats.last_environment_lower = std::min(stats.last_environment_lower, closest.clearance - guard);
                    environment_h[link]=closest.clearance-guard;
                    // Exact nearest-k selection: only a certified lower bound
                    // above the current kth evaluated value can omit a sphere.
                    const auto less = [&](const auto& a, const auto& b) {
                        return a.first != b.first ? a.first < b.first
                                                  : group_ids[link][a.second] < group_ids[link][b.second];
                    };
                    if (!fused_queries && rows_per_link > 1)
                    {
                        best.front().first =
                            field->value(group_points[link][closest.index]) - group_radii[link][closest.index];
                        ++stats.topk_values;
                        auto& sorted = order[link];
                        const auto& lower_bound = group_cache[link].lower;
                        std::sort(sorted.begin(), sorted.end(),
                                  [&](auto a, auto b)
                                  {
                                      return lower_bound[a] != lower_bound[b] ? lower_bound[a] < lower_bound[b]
                                                                              : group_ids[link][a] < group_ids[link][b];
                                  });
                        for (const auto i : sorted)
                        {
                            if (i == closest.index) continue;
                            if (best.size() == static_cast<std::size_t>(rows_per_link) &&
                                lower_bound[i] > best.back().first + guard)
                                break;
                            const double value = field->value(group_points[link][i]) - group_radii[link][i];
                            if (!std::isfinite(value)) throw std::runtime_error("nonfinite nearest-k value");
                            ++stats.topk_values;
                            best.emplace_back(value, i);
                            std::sort(best.begin(), best.end(), less);
                            if (best.size() > static_cast<std::size_t>(rows_per_link)) best.pop_back();
                        }
                    }
                    if (!fused_queries && required_pairs && !required_pairs->empty())
                    {
                        SelectionBuffer retained(fixed_selection);
                        for (const auto& key : *required_pairs)
                        {
                            auto found = std::find_if(group_ids[link].begin(), group_ids[link].end(),
                                                      [&](std::size_t id) { return balls[id].key == key; });
                            if (found == group_ids[link].end()) continue;
                            const auto index = static_cast<std::size_t>(found - group_ids[link].begin());
                            if (std::any_of(retained.begin(), retained.end(),
                                            [&](const auto& p) { return p.second == index; }))
                                continue;
                            retained.emplace_back(field->value(group_points[link][index]) - group_radii[link][index],
                                                  index);
                        }
                        if (retained.size() > static_cast<std::size_t>(rows_per_link))
                            return Result<double>::failure(
                                ErrorCode::kInfeasible,
                                "required environment working set exceeds per-link row capacity");
                        for (const auto& value : best)
                            if (retained.size() < static_cast<std::size_t>(rows_per_link) &&
                                std::none_of(retained.begin(), retained.end(),
                                             [&](const auto& p) { return p.second == value.second; }))
                                retained.push_back(value);
                        best.swap(retained);
                    }
                    // One shared spatial Jacobian, up to three point/normal rows.
                    if (reuse_kinematics)
                    {
                        auto shared = sharedJacobian(original, q, link, poses);
                        if (!shared) return Result<double>::failure(shared.code, shared.message);
                        if(borrow_jacobians)jac_views[link]=shared.value;
                        else jac[link] = *shared.value;
                    }
                    else
                        jac[link] = original.scene().robot->ComputeJacobian(mq, link, &zero);
                    for (const auto& selected : best)
                    {
                        const auto index = selected.second;
                        const auto id = group_ids[link][index];
                        method05::Point gradient;
                        if (fused_queries)
                        {
                            const auto found = std::find_if(fused.selected.begin(), fused.selected.begin() + fused.size,
                                                            [&](const auto& value) { return value.index == index; });
                            gradient = found->gradient;
                        }
                        else
                        {
                            gradient = index == closest.index ? closest.gradient
                                                              : field->sample(group_points[link][index]).gradient;
                            if (index != closest.index) ++stats.topk_gradients;
                        }
                        std::optional<cbf::CbfRow> temporary;
                        if(!inplace_rows)temporary.emplace();
                        auto& row=inplace_rows ? rows.emplace_back() : *temporary;
                        row.h = selected.first - guard;
                        row.pair_key = rows_per_link == 1 && (!required_pairs || required_pairs->empty())
                                           ? "link_min/" + std::to_string(link)
                                           : balls[id].key;
                        row.link_index = link;
                        const Eigen::Vector3d g(gradient[0], gradient[1], gradient[2]);
                        const auto moment = centers[id].cross(g).eval();
                        const auto& jacobian=borrow_jacobians ? *jac_views[link] : jac[link];
                        double norm = 0;
                        const int gradient_columns=pose_jacobians && relative_self_jacobians ? link : 6;
                        for (int j = 0; j < gradient_columns; ++j)
                        {
                            row.grad[j] = g.dot(jacobian.block<3, 1>(3, j)) + moment.dot(jacobian.block<3, 1>(0, j));
                            norm += row.grad[j] * row.grad[j];
                        }
                        row.active = norm > 1e-20;
                        minimum = std::min(minimum, row.h);
                        if(!inplace_rows)rows.push_back(std::move(row));
                        ++stats.exact;
                    }
                }
                stats.max_environment_rows =
                    std::max(stats.max_environment_rows, static_cast<std::uint64_t>(6 * rows_per_link));
                stats.selection += seconds(selection);
                if(environment_motion_certificate)
                {
                    auto& cache=shared_environment_motion ? *shared_environment_motion : local_environment_motion;
                    cache.remember(poses,environment_h,safe);
                }
                // Required rows may occupy every slot. The returned minimum
                // still covers all spheres, including an unselected witness.
                return Result<double>::success(std::min(minimum, stats.last_environment_lower));
            }
            const auto coarse_begin = Clock::now();
            // Reuse the external SIMD lower-bound pass, retaining every
            // sphere's support key and bound. The single winning sphere is
            // used only for the scalar minimum, never as the constraint set.
            const auto closest = method05::minimum_pruned_fast(*field, query_points, augmented_radii, ids, coarse_cache,
                                                               true, true, false);
            stats.selection += seconds(coarse_begin);
            stats.considered += balls.size();
            stats.last_environment_lower = closest.clearance - guard;
            const auto self_begin = Clock::now();
            auto self = selfRows(original, q, poses, rows);
            stats.self += seconds(self_begin);
            if (!self) return Result<double>::failure(self.code, self.message);
            canonicalSelfRows(rows);
            if (reuse_kinematics)
                for (int link = 1; link <= 6; ++link)
                {
                    auto shared = original.worldOriginJacobian(q, link);
                    if (!shared) return Result<double>::failure(shared.code, shared.message);
                    jac[link] = *shared.value;
                }
            double minimum = stats.last_environment_lower;
            for (const auto& row : rows) minimum = std::min(minimum, row.h);
            rows.reserve(rows.size() + balls.size());
            const auto selection_begin = Clock::now();
            Eigen::Vector3d movement[7];
            for (int link = 1; link <= 6; ++link)
            {
                movement[link].setZero();
                for (int j = 0; j < 6; ++j)
                    for (int a = 0; a < 3; ++a)
                    {
                        const int b = (a + 1) % 3, c = (a + 2) % 3;
                        const double wb = jac[link](b, j), wc = -jac[link](c, j), v = jac[link](a + 3, j);
                        const double low = v + std::min(wb * body_low[link][c], wb * body_high[link][c]) +
                                           std::min(wc * body_low[link][b], wc * body_high[link][b]);
                        const double high = v + std::max(wb * body_low[link][c], wb * body_high[link][c]) +
                                            std::max(wc * body_low[link][b], wc * body_high[link][b]);
                        movement[link][a] += std::max(std::abs(low), std::abs(high)) * radius[j];
                    }
            }
            candidates.clear();
            for (std::size_t i = 0; i < balls.size(); ++i)
            {
                const auto& ball = balls[i];
                std::size_t at[3];
                for (int a = 0; a < 3; ++a) at[a] = coarse_cache.keys[i][a] - bounds.lower[a];
                const auto* tile =
                    tiles->data + 4 * (at[0] / tile_size + tx * (at[1] / tile_size + ty * (at[2] / tile_size)));
                const double low = std::max(tile[0] - shift - ball.radius - safe - guard, coarse_cache.lower[i]);
                double variation = 0;
                for (int a = 0; a < 3; ++a) variation += tile[a + 1] * movement[ball.link][a];
                if (filter && low - variation >= tolerance + guard)
                {
                    ++stats.pruned;
                    continue;
                }
                candidates.push_back(i);
            }
            stats.selection += seconds(selection_begin);
            const auto spatial = Clock::now();
            for (auto i : candidates)
            {
                const auto& ball = balls[i];
                const auto& p = centers[i];
                method05::Sample sample;
                if (i == closest.index)
                {
                    sample = {closest.field_value, closest.gradient};
                    ++stats.reused_gradient;
                }
                else
                    sample = field->sample(query_points[i]);
                ++stats.exact;
                cbf::CbfRow row;
                row.h = sample.value - shift - ball.radius - safe;
                row.pair_key = ball.key;
                row.link_index = ball.link;
                const Eigen::Vector3d g(sample.gradient[0], sample.gradient[1], sample.gradient[2]);
                const auto moment = p.cross(g).eval();
                double norm = 0;
                for (int j = 0; j < 6; ++j)
                {
                    row.grad[j] =
                        g.dot(jac[ball.link].block<3, 1>(3, j)) + moment.dot(jac[ball.link].block<3, 1>(0, j));
                    norm += row.grad[j] * row.grad[j];
                }
                row.active = norm > 1e-20;
                minimum = std::min(minimum, row.h);
                rows.push_back(std::move(row));
            }
            stats.spatial += seconds(spatial);
            return Result<double>::success(minimum);
        }
    };
    struct BsplineProvider::Pool
    {
        struct Worker
        {
            std::unique_ptr<Impl> geometry;
            collision::CollisionQuery query;
            std::uint64_t completed_jobs = 0, last_epoch = 0, batch_jobs_begin = 0;
            double work_seconds = 0, wake_seconds = 0, finish_seconds = 0, maximum_finish_seconds = 0,
                   last_finish_seconds = 0, cpu_begin = 0;
            Clock::time_point work_started;
            Impl::Stats before;
            QueryThreadStats usage_before,usage;
            Timing last;
            std::vector<SelfMotionCertificate> owned_self_motion;
            std::vector<EnvironmentMotionCertificate> owned_environment_motion;
        };
        Json request;
        int count, chunk_size;
        bool dynamic_schedule, thread_timing, task_completion, caller_participates;
        std::vector<int> worker_cpus;
        std::vector<std::unique_ptr<Worker>> workers;
        std::unique_ptr<QueryBatchExecutor> executor;
        const std::function<void(std::size_t)>* stage_task=nullptr;
        struct OwnedInput
        {
            JointPosition anchor{}, maximum_deviation{};
            std::vector<std::string> required;
            bool clearance_only = false;
            double reduction = 0;
            std::size_t sample = 0;
            std::uint64_t epoch = 0;
            Clock::time_point published;
        };
        struct OwnedOutput
        {
            Result<double> result;
            std::vector<cbf::CbfRow> rows;
            Timing timing;
            double finished = 0;
            int lane = -1;
        };
        std::unique_ptr<OwnedQueryExecutor<OwnedInput,OwnedOutput>> owned_executor;
        std::uint64_t hedged_queries = 0, batches_with_pending_callbacks = 0;
        std::uint64_t owned_epoch = 0;
        const std::vector<collision::PredictionGeometryRequest>* jobs = nullptr;
        std::vector<Result<double>>* outputs = nullptr;
        std::vector<Result<double>> output_storage;
        std::vector<SelfMotionCertificate> self_motion_slots;
        std::vector<EnvironmentMotionCertificate> environment_motion_slots;
        double batch_wall = 0, finish_spread = 0;
        Clock::time_point batch_started;
        std::uint64_t batches = 0;
        std::uint64_t initializations = 0;
        std::uint64_t spin_completions=0,parked_batches=0;
        Timing timing;
        std::ofstream capture;
        std::size_t captured_batches = 0;

        explicit Pool(const Json& r)
            : request(r), count(r.value("query_workers", 1)), chunk_size(r.value("query_chunk_size", 1)),
              dynamic_schedule(r.value("query_dynamic_schedule", false)),
              thread_timing(r.value("query_thread_timing", false)),
              task_completion(r.value("query_task_completion", false)),
              caller_participates(r.value("query_caller_participates", false))
        {
            if (count < 1 || count > 8) throw std::invalid_argument("query_workers must be in 1..8");
            if (chunk_size < 1 || chunk_size > 32) throw std::invalid_argument("query_chunk_size must be in 1..32");
            if (task_completion && !dynamic_schedule)
                throw std::invalid_argument("task completion requires dynamic query scheduling");
            if (caller_participates && (!dynamic_schedule || !task_completion || r.value("pin_query_workers", false)))
                throw std::invalid_argument("caller queries require dynamic completion and unpinned workers");
            const int hedge_us = r.value("query_hedge_us",0);
            if (hedge_us && (hedge_us < 50 || hedge_us > 5000 || count < 2 || !caller_participates ||
                             !r.value("kinematics_only",false) || r.value("self_backend",std::string("shua")) != "shua"))
                throw std::invalid_argument("owned query hedging requires 50..5000 us and the static SHUA caller pool");
            if (r.value("pin_query_workers", false))
            {
                cpu_set_t available;
                CPU_ZERO(&available);
                if (sched_getaffinity(0, sizeof(available), &available))
                    throw std::runtime_error("cannot read permitted worker CPUs");
                for (int cpu=0; cpu<CPU_SETSIZE && worker_cpus.size()<static_cast<std::size_t>(count); ++cpu)
                    if (CPU_ISSET(cpu, &available)) worker_cpus.push_back(cpu);
                if (worker_cpus.size() != static_cast<std::size_t>(count))
                    throw std::invalid_argument("pinning requires one permitted CPU per query worker");
            }
            if(r.contains("query_affinity_cpus"))
                worker_cpus=requestedQueryCpus(r);
            output_storage.reserve(4096);
            if (r.contains("capture_query_batches"))
            {
                capture.open(r.at("capture_query_batches").get<std::string>(), std::ios::binary);
                if (!capture) throw std::runtime_error("cannot create offline query capture");
                capture.write("MPCQRY01", 8);
            }
        }
        ~Pool() { if (executor) executor->stop(); if (owned_executor) owned_executor->stop(); }
        void initialize(const Impl& shared, const collision::CollisionQuery::Config& config)
        {
            if (executor || owned_executor) return;
            if(request.value("self_motion_certificate",false))
            {
                // A logical sample is assigned to one task per synchronous
                // batch. Slots survive worker reassignment; no slot is read or
                // written by two tasks concurrently. Larger unusual batches
                // simply use the worker-local conservative cache instead.
                const auto slots=predictionMotionCacheSlots(request);
                self_motion_slots.resize(slots);
            }
            if(request.value("environment_motion_certificate",false))
                environment_motion_slots.resize(predictionMotionCacheSlots(request));
            workers.clear();
            collision::SceneLoaderOptions options;
            options.load_flange_tools = false;
            for (int lane=0; lane<count; ++lane)
            {
                auto worker = std::make_unique<Worker>();
                auto scene = collision::SceneLoader::clone(request.at("scene_dir"), 1+lane, options);
                if (!scene) throw std::runtime_error(scene.message);
                auto loaded = worker->query.initialize(std::move(scene.value), config);
                if (!loaded) throw std::runtime_error(loaded.message);
                worker->geometry = std::make_unique<Impl>(request, shared.filter, &shared);
                if (request.value("query_hedge_us",0))
                {
                    const auto slots = predictionMotionCacheSlots(request);
                    if (shared.self_motion_certificate) worker->owned_self_motion.resize(slots);
                    if (shared.environment_motion_certificate) worker->owned_environment_motion.resize(slots);
                }
                workers.push_back(std::move(worker));
            }
            if (request.value("query_hedge_us",0))
            {
                using Executor = OwnedQueryExecutor<OwnedInput,OwnedOutput>;
                typename Executor::Callbacks c;
                c.start = [this](int) {if(request.value("query_realtime_priority",0))pthread_setname_np(pthread_self(),"mmpc_geo");};
                const int row_capacity = request.at("bspline_row_capacity");
                if (row_capacity < 1 || row_capacity > 4096) throw std::invalid_argument("invalid owned query row capacity");
                c.prepare = [row_capacity](OwnedInput& in,OwnedOutput& out)
                {in.required.reserve(row_capacity);out.rows.reserve(row_capacity);};
                c.configure = [this](int lane,std::thread::native_handle_type thread)
                {
                    if (worker_cpus.empty()) return;
                    cpu_set_t mask;CPU_ZERO(&mask);CPU_SET(worker_cpus[lane],&mask);
                    if (pthread_setaffinity_np(thread,sizeof(mask),&mask)) throw std::runtime_error("cannot pin owned query worker");
                };
                c.task = [this](int lane,const OwnedInput& in,OwnedOutput& out)
                {
                    auto& w = *workers[lane];
                    const auto begin = Clock::now();
                    const double cpu_begin = thread_timing ? threadCpuSeconds() : 0;
                    const auto before = w.geometry->stats;
                    const auto original_before = w.query.queryCounts().full_scene;
                    // Duplicate queries may write only worker-local caches.
                    w.geometry->batch_snapshot = true;
                    if (w.last_epoch != in.epoch)
                    {w.geometry->snapshot_verified=false;w.last_epoch=in.epoch;}
                    w.geometry->temporal_slot = in.sample;
                    out.result = w.geometry->query(w.query,in.anchor,in.maximum_deviation,out.rows,
                        in.clearance_only,&in.required,in.reduction,
                        in.sample < w.owned_self_motion.size() ? &w.owned_self_motion[in.sample] : nullptr,
                        in.sample < w.owned_environment_motion.size() ? &w.owned_environment_motion[in.sample] : nullptr);
                    if (w.query.queryCounts().full_scene != original_before)
                        throw std::runtime_error("owned worker queried original environment");
                    out.timing = {};
                    out.timing.critical_work = seconds(begin);
                    out.timing.critical_cpu = thread_timing ? threadCpuSeconds()-cpu_begin : 0;
                    out.timing.critical_fk = w.geometry->stats.fk-before.fk;
                    out.timing.critical_environment = w.geometry->stats.selection-before.selection;
                    out.timing.critical_self = w.geometry->stats.self-before.self;
                    out.finished = seconds(in.published);out.lane = lane;
                    w.geometry->stats.total += out.timing.critical_work;
                    w.work_seconds += out.timing.critical_work;
                    w.last.critical_cpu += out.timing.critical_cpu;
                    ++w.completed_jobs;
                };
                const auto capacity = predictionMotionCacheSlots(request);
                owned_executor = std::make_unique<Executor>(count,capacity,request.at("query_hedge_us"),std::move(c));
                ++initializations;
                return;
            }
            QueryBatchExecutor::Callbacks callbacks;
            callbacks.start = [this](int) {if(request.value("query_realtime_priority",0))pthread_setname_np(pthread_self(),"mmpc_geo");};
            callbacks.enter = [this](int lane, std::uint64_t epoch)
            {
                if(stage_task) return;
                auto& w = *workers[lane];
                w.geometry->batch_snapshot=request.value("batch_snapshot_check",false);
                w.geometry->snapshot_verified=false;
                w.work_started = Clock::now();
                w.before = w.geometry->stats;
                w.cpu_begin = thread_timing ? threadCpuSeconds() : 0;
                if (thread_timing) w.usage_before = QueryThreadStats::read();
                w.last_epoch = epoch;
                w.batch_jobs_begin = w.completed_jobs;
                w.last.critical_wake = std::chrono::duration<double>(w.work_started-batch_started).count();
                w.wake_seconds += w.last.critical_wake;
            };
            callbacks.task = [this](int lane, std::size_t i)
            {
                if(stage_task) {(*stage_task)(i);return;}
                auto& w = *workers[lane];
                const auto begin = Clock::now();
                try
                {
                    const auto& item = (*jobs)[i];
                    if (!item.rows) throw std::runtime_error("null batch row destination");
                    const auto before = w.query.queryCounts().full_scene;
                    w.geometry->temporal_slot = i;
                    (*outputs)[i] = w.geometry->query(w.query, item.anchor, item.maximum_deviation, *item.rows,
                                                     item.clearance_only, item.required_pairs,
                                                     item.environment_clearance_reduction_m,
                                                     i<self_motion_slots.size() ? &self_motion_slots[i] : nullptr,
                                                     i<environment_motion_slots.size() ? &environment_motion_slots[i] : nullptr);
                    if (w.query.queryCounts().full_scene != before)
                        throw std::runtime_error("worker queried original environment");
                }
                catch (const std::exception& e)
                {
                    (*outputs)[i] = Result<double>::failure(ErrorCode::kModelError,e.what());
                }
                w.geometry->stats.total += seconds(begin);
                ++w.completed_jobs;
            };
            callbacks.leave = [this](int lane, std::uint64_t)
            {
                if(stage_task) return;
                auto& w = *workers[lane];
                w.geometry->batch_snapshot=false;
                w.last_finish_seconds = seconds(batch_started);
                w.last.critical_work = seconds(w.work_started);
                w.last.critical_cpu = thread_timing ? threadCpuSeconds()-w.cpu_begin : 0;
                w.usage = thread_timing ? QueryThreadStats::read()-w.usage_before : QueryThreadStats{};
                w.last.critical_fk = w.geometry->stats.fk-w.before.fk;
                w.last.critical_environment = w.geometry->stats.selection-w.before.selection;
                w.last.critical_self = w.geometry->stats.self-w.before.self;
                w.work_seconds += w.last.critical_work;
                w.finish_seconds += w.last_finish_seconds;
                w.maximum_finish_seconds = std::max(w.maximum_finish_seconds,w.last_finish_seconds);
            };
            callbacks.configure = [this](int lane, std::thread::native_handle_type thread)
            {
                if (worker_cpus.empty()) return;
                cpu_set_t mask;
                CPU_ZERO(&mask);
                CPU_SET(worker_cpus[lane],&mask);
                if (pthread_setaffinity_np(thread,sizeof(mask),&mask))
                    throw std::runtime_error("cannot pin geometry worker");
            };
            executor = std::make_unique<QueryBatchExecutor>(count,chunk_size,dynamic_schedule,task_completion,
                                                            std::move(callbacks),caller_participates,
                                                            request.value("query_wait_spin_us",0),
                                                            request.value("query_worker_spin_us",0));
            ++initializations;
        }
    };
    BsplineProvider::BsplineProvider(const Json& r, bool filter)
        : impl_(std::make_unique<Impl>(r, filter)), pool_(std::make_unique<Pool>(r))
    {
    }
    BsplineProvider::~BsplineProvider() = default;
    void BsplineProvider::runStageTasks(std::size_t count,const std::function<void(std::size_t)>& task)
    {
        if(!task || !count || count>std::size_t(pool_->request.value("horizon",32)+1) ||
           !pool_->executor || pool_->owned_executor || pool_->jobs || pool_->stage_task)
            throw std::runtime_error("feedback stage executor requires an initialized idle synchronous query pool");
        pool_->stage_task=&task;
        struct Clear {Pool& pool;~Clear(){pool.stage_task=nullptr;}} clear{*pool_};
        pool_->executor->run(count);
    }

    Result<double> BsplineProvider::queryWithClearance(collision::CollisionQuery& original,
                                                     const collision::PredictionGeometryRequest& request)
    {
        if (!request.rows)
            return Result<double>::failure(ErrorCode::kInvalidArgument, "null scheduled geometry rows");
        const auto started = Clock::now();
        try
        {
            auto result = impl_->query(original, request.anchor, request.maximum_deviation, *request.rows,
                                      request.clearance_only, request.required_pairs,
                                      request.environment_clearance_reduction_m);
            // A stationary horizon can use only this serial entry throughout
            // prepareStep(). Create the declared batch resources here too,
            // before a later moving target enters the timed control loop.
            if (result && pool_->count > 1) pool_->initialize(*impl_, original.config());
            impl_->stats.total += seconds(started);
            return result;
        }
        catch (const std::exception& e)
        {
            return Result<double>::failure(ErrorCode::kModelError, e.what());
        }
    }
    bool BsplineProvider::usesBatchQueries() const noexcept { return true; }
    bool BsplineProvider::supportsClearanceQueries() const noexcept
    {
        if(impl_->use_shua && impl_->clearance_validation && !impl_->candidate_linearization &&
           impl_->adaptive_candidate_linearization)++impl_->adaptive_row_choices;
        return impl_->use_shua && impl_->clearance_validation && !impl_->candidate_linearization &&
               !impl_->adaptive_candidate_linearization;
    }
    void BsplineProvider::setCandidateLinearization(bool enabled) noexcept
    {
        impl_->candidate_linearization = enabled;
    }
    Result<double> BsplineProvider::queryClearance(collision::CollisionQuery& q, const JointPosition& p,
                                                   std::vector<cbf::CbfRow>& rows)
    {
        const auto started = Clock::now();
        try
        {
            auto result = impl_->query(q, p, {}, rows, true);
            impl_->stats.total += seconds(started);
            return result;
        }
        catch (const std::exception& e)
        {
            return Result<double>::failure(ErrorCode::kModelError, e.what());
        }
    }

    Result<std::vector<double>> BsplineProvider::queryBatch(
        collision::CollisionQuery& original, const std::vector<collision::PredictionGeometryRequest>& requests)
    {
        using Out = Result<std::vector<double>>;
        const auto start = Clock::now();
        // Only the master updates this preference, after a complete ordered
        // full-row batch. Distances/gradients are never reused at another pose.
        const auto remember_minimum = [&](const std::vector<double>& minima)
        {
            if(impl_->candidate_rows_below_m<0 || requests.empty() || minima.empty() ||
               std::any_of(requests.begin(),requests.end(),[](const auto& r){return r.clearance_only;}))return;
            impl_->adaptive_candidate_linearization=
                *std::min_element(minima.begin(),minima.end())<=impl_->candidate_rows_below_m;
        };
        // Explicit offline instrumentation only. Captured runs must never be
        // used as runtime latency evidence; replay timing excludes this I/O.
        if (pool_->capture.is_open())
        {
            if (++pool_->captured_batches > 10000) return Out::failure(ErrorCode::kInvalidArgument, "query capture capacity exceeded");
            Json batch = Json::array();
            for (const auto& r : requests)
                batch.push_back({{"q", std::vector<double>(r.anchor.begin(), r.anchor.begin()+6)},
                                 {"radius", std::vector<double>(r.maximum_deviation.begin(), r.maximum_deviation.begin()+6)},
                                 {"clearance_only", r.clearance_only},
                                 {"environment_clearance_reduction_m", r.environment_clearance_reduction_m},
                                 {"required", r.required_pairs ? *r.required_pairs : std::vector<std::string>{}}});
            const auto bytes = Json::to_msgpack(batch);
            const std::uint64_t size = bytes.size();
            pool_->capture.write(reinterpret_cast<const char*>(&size), sizeof(size));
            pool_->capture.write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
            if (!pool_->capture) return Out::failure(ErrorCode::kModelError, "offline query capture write failed");
        }
        // A realtime profile must create every named worker during warmup,
        // even when pose deduplication leaves only one stationary request.
        // Otherwise later nonstationary queries would create unscheduled lanes.
        if (pool_->count == 1 || requests.empty() ||
            (requests.size() < 2 && !pool_->request.value("query_realtime_priority",0) &&
             !(pool_->request.contains("feedback_control") &&
               pool_->request.at("feedback_control").value("qp_parallel_rows",false))))
        {
            auto result=PredictionGeometryProvider::queryBatch(original,requests);
            if(result)remember_minimum(result.value);
            return result;
        }
        try
        {
            auto valid = impl_->verify(original.scene());
            if (!valid) return Out::failure(valid.code, valid.message);
            pool_->initialize(*impl_, original.config());
            const auto& config = original.config();
            const auto& saved = pool_->workers.front()->query.config();
            if (config.safe_distance_m != saved.safe_distance_m ||
                config.self_activation_distance_m != saved.self_activation_distance_m ||
                config.include_self_collision != saved.include_self_collision || config.max_rows != saved.max_rows ||
                config.max_rows_per_group != saved.max_rows_per_group)
                return Out::failure(ErrorCode::kModelError,
                                    "collision configuration changed after pool initialization");
            if (pool_->owned_executor)
            {
                auto& caller = *pool_->workers.back();
                const double caller_work = caller.work_seconds, caller_cpu = caller.last.critical_cpu;
                const auto caller_jobs = caller.completed_jobs;
                std::vector<double> minima(requests.size());
                std::optional<Result<double>> error;
                std::array<double,8> lane_finish{};
                std::array<Timing,8> lane_timing{};
                const auto epoch = ++pool_->owned_epoch;
                const auto report = pool_->owned_executor->run(requests.size(),
                    [&](std::size_t i,Pool::OwnedInput& in)
                    {
                        const auto& r = requests[i];
                        if (!r.rows) throw std::invalid_argument("null owned row destination");
                        in.anchor=r.anchor;in.maximum_deviation=r.maximum_deviation;in.clearance_only=r.clearance_only;
                        in.reduction=r.environment_clearance_reduction_m;in.sample=i;in.published=start;
                        in.epoch=epoch;
                        if (r.required_pairs) in.required=*r.required_pairs; else in.required.clear();
                    },
                    [&](std::size_t i,Pool::OwnedOutput& out)
                    {
                        requests[i].rows->swap(out.rows);minima[i]=out.result.value;
                        if (!out.result && !error) error=out.result;
                        auto& timing = lane_timing[out.lane];
                        timing.critical_work += out.timing.critical_work;
                        timing.critical_cpu += out.timing.critical_cpu;
                        timing.critical_fk += out.timing.critical_fk;
                        timing.critical_environment += out.timing.critical_environment;
                        timing.critical_self += out.timing.critical_self;
                        lane_finish[out.lane] = std::max(lane_finish[out.lane],out.finished);
                    });
                const auto critical_lane = std::max_element(lane_finish.begin(),lane_finish.end())-lane_finish.begin();
                const auto& critical = lane_timing[critical_lane];
                pool_->hedged_queries += report.hedges;
                pool_->batches_with_pending_callbacks += report.still_active > 0;
                pool_->timing.critical_fk += critical.critical_fk;
                pool_->timing.critical_environment += critical.critical_environment;
                pool_->timing.critical_self += critical.critical_self;
                pool_->timing.critical_cpu += critical.critical_cpu;
                pool_->timing.critical_work += critical.critical_work;
                pool_->timing.caller_work += caller.work_seconds-caller_work;
                pool_->timing.caller_cpu += caller.last.critical_cpu-caller_cpu;
                pool_->timing.caller_jobs += caller.completed_jobs-caller_jobs;
                pool_->batch_wall += seconds(start);++pool_->batches;
                if (error) return Out::failure(error->code,error->message);
                remember_minimum(minima);
                return Out::success(std::move(minima));
            }
            auto& outputs = pool_->output_storage;
            outputs.resize(requests.size());
            pool_->jobs = &requests;
            pool_->outputs = &outputs;
            struct ClearBatch
            {
                Pool& pool;
                ~ClearBatch() { pool.jobs = nullptr; pool.outputs = nullptr; }
            } clear{*pool_};
            pool_->batch_started = Clock::now();
            const auto dispatched = pool_->executor->run(requests.size());
            pool_->spin_completions+=dispatched.spin_completed;
            pool_->parked_batches+=dispatched.parked;
            pool_->timing.skipped_workers += pool_->count-dispatched.admitted_workers;
            double first = INFINITY, last = 0;
            const Pool::Worker* critical = nullptr;
            for (const auto& worker : pool_->workers)
            {
                if (worker->last_epoch != dispatched.epoch) continue;
                const bool caller = pool_->caller_participates && worker.get() == pool_->workers.back().get();
                if (caller)
                {
                    pool_->timing.caller_work += worker->last.critical_work;
                    pool_->timing.caller_cpu += worker->last.critical_cpu;
                    pool_->timing.caller_jobs += worker->completed_jobs-worker->batch_jobs_begin;
                }
                else
                {
                    pool_->timing.minor_faults += worker->usage.minor_faults;
                    pool_->timing.major_faults += worker->usage.major_faults;
                    pool_->timing.voluntary_switches += worker->usage.voluntary;
                    pool_->timing.involuntary_switches += worker->usage.involuntary;
                }
                // The last-finish increment is recorded independently of the
                // cumulative per-thread work and wake intervals below.
                const double finish = worker->last_finish_seconds;
                first = std::min(first, finish);
                last = std::max(last, finish);
                if (!critical || finish > critical->last_finish_seconds) critical = worker.get();
            }
            if (critical)
            {
                if (critical->completed_jobs == critical->batch_jobs_begin) ++pool_->timing.idle_barrier_batches;
                pool_->timing.critical_fk += critical->last.critical_fk;
                pool_->timing.critical_environment += critical->last.critical_environment;
                pool_->timing.critical_self += critical->last.critical_self;
                pool_->timing.critical_cpu += critical->last.critical_cpu;
                pool_->timing.critical_work += critical->last.critical_work;
                pool_->timing.critical_wake += critical->last.critical_wake;
            }
            // Per-batch spread is added by the workers' most recent durations.
            pool_->finish_spread += last - first;
            pool_->batch_wall += seconds(start);
            ++pool_->batches;
            // Publish in input order; scheduling cannot change row order.
            std::vector<double> minima;
            minima.reserve(outputs.size());
            for (const auto& output : outputs)
            {
                if (!output) return Out::failure(output.code, output.message);
                minima.push_back(output.value);
            }
            remember_minimum(minima);
            return Out::success(std::move(minima));
        }
        catch (const std::exception& e)
        {
            return Out::failure(ErrorCode::kModelError, e.what());
        }
    }
    collision::CollisionQuery::QueryCounts BsplineProvider::workerQueryCounts() const
    {
        if (pool_->owned_executor) pool_->owned_executor->drain();
        collision::CollisionQuery::QueryCounts result;
        for (const auto& worker : pool_->workers)
        {
            const auto counts = worker->query.queryCounts();
            result.full_scene += counts.full_scene;
            result.self_only += counts.self_only;
        }
        return result;
    }
    BsplineProvider::Timing BsplineProvider::timing() const noexcept
    {
        auto result = pool_->timing;
        result.batch_wall = pool_->batch_wall;
        result.finish_spread = pool_->finish_spread;
        return result;
    }
    Result<double> BsplineProvider::query(collision::CollisionQuery& q, const JointPosition& p, const JointPosition& r,
                                          std::vector<cbf::CbfRow>& rows)
    {
        const auto started = Clock::now();
        try
        {
            auto value = impl_->query(q, p, r, rows);
            impl_->stats.total += seconds(started);
            return value;
        }
        catch (const std::exception& e)
        {
            return Result<double>::failure(ErrorCode::kModelError, e.what());
        }
    }
    Result<double> BsplineProvider::queryWorkingSet(collision::CollisionQuery& q, const JointPosition& p,
                                                    const JointPosition& radius,
                                                    const std::vector<std::string>& required,
                                                    std::vector<cbf::CbfRow>& rows)
    {
        const auto started = Clock::now();
        try
        {
            auto result = impl_->query(q, p, radius, rows, false, &required);
            impl_->stats.total += seconds(started);
            return result;
        }
        catch (const std::exception& e)
        {
            return Result<double>::failure(ErrorCode::kModelError, e.what());
        }
    }
    Json BsplineProvider::statistics() const
    {
        if (pool_->owned_executor) pool_->owned_executor->drain();
        auto s = impl_->stats;
        std::uint64_t shua_queries = 0, shua_checks = 0, witness_changes = 0, global_queries = 0, tree_refits = 0,
                      group_batches = 0, sphere_node_tests=0;
        std::uint64_t world_node_updates=0;
        std::uint64_t self_bound_queries=0,self_bound_certificates=0,environment_bound_queries=0,environment_bound_certificates=0;
        double placement_time = 0, packing_time = 0, search_time = 0;
        std::uint64_t temporal_queries = 0, temporal_bounds = 0;
        std::uint64_t cell_hits = 0, cell_misses = 0, cell_stores = 0, cell_invalidations = 0;
        double field_bounds=0,field_supports=0,field_values=0,field_gradients=0,field_seed=0,field_candidates=0;
        const auto accumulate_temporal = [&](const Impl& implementation)
        {
            if (implementation.cell_supports)
            {
                const auto& c = *implementation.cell_supports;
                cell_hits += c.hits; cell_misses += c.misses; cell_stores += c.stores;
                cell_invalidations += c.invalidations;
            }
            environment_bound_queries+=implementation.global_workspace.validation_bound_queries;
            environment_bound_certificates+=implementation.global_workspace.validation_bound_certificates;
            const auto add_field=[&](const method05::PrunedCache& cache){const auto& t=cache.statistics;
                field_bounds+=t.bound_seconds;field_supports+=t.support_seconds;field_values+=t.value_seconds;
                field_gradients+=t.gradient_seconds;field_seed+=t.seed_seconds;field_candidates+=t.candidate_filter_seconds;};
            add_field(implementation.coarse_cache);for(const auto& c:implementation.group_cache)add_field(c);

            for (const auto& slot : implementation.temporal_cache)
                for (const auto& cache : slot)
                {
                    temporal_queries += cache.queries;
                    temporal_bounds += cache.improved_bounds;
                }
        };
        accumulate_temporal(*impl_);
        Json worker_timings = Json::array();
        Json self_pairs = Json::array();
        const auto accumulate_self = [&](const Impl& implementation)
        {
            if (!implementation.shua_self) return;
            shua_queries += implementation.shua_self->queries;
            global_queries += implementation.shua_self->global_queries;
            self_bound_queries+=implementation.shua_self->validation_bound_queries;
            self_bound_certificates+=implementation.shua_self->validation_bound_certificates;
            tree_refits += implementation.shua_self->tree_refits;
            group_batches += implementation.shua_self->group_batches;
            placement_time += implementation.shua_self->placement_seconds;
            packing_time += implementation.shua_self->packing_seconds;
            search_time += implementation.shua_self->kernel_seconds;
            shua_checks += implementation.shua_self->checks;
            witness_changes += implementation.shua_self->witness_changes;
            sphere_node_tests+=implementation.shua_self->sphere_bounds.node_tests;
            world_node_updates+=implementation.shua_self->sphere_bounds.world_node_updates;
            if (implementation.shua_self->pairCount()) self_pairs = implementation.shua_self->pairInventory();
        };
        accumulate_self(*impl_);
        std::uint64_t evaluations = impl_->coarse_cache.statistics.evaluated_spheres;
        std::uint64_t gradients = impl_->coarse_cache.statistics.gradient_queries;
        std::uint64_t support_reuses = 0;
        for (const auto& cache : impl_->group_cache)
        {
            evaluations += cache.statistics.evaluated_spheres;
            gradients += cache.statistics.gradient_queries;
            support_reuses += cache.statistics.reused_stencils;
        }
        for (const auto& worker : pool_->workers)
        {
            accumulate_temporal(*worker->geometry);
            worker_timings.push_back({{"caller", pool_->caller_participates && worker.get() == pool_->workers.back().get()},
                                      {"completed_jobs", worker->completed_jobs},
                                      {"work_seconds", worker->work_seconds},
                                      {"wake_seconds", worker->wake_seconds},
                                      {"finish_seconds", worker->finish_seconds},
                                      {"maximum_finish_seconds", worker->maximum_finish_seconds}});
            accumulate_self(*worker->geometry);
            const auto& t = worker->geometry->stats;
            s.queries += t.queries;
            s.validations += t.validations;
            s.considered += t.considered;
            s.pruned += t.pruned;
            s.exact += t.exact;
            s.fallbacks += t.fallbacks;
            s.refinements += t.refinements;
            s.original_retries += t.original_retries;
            s.reused_gradient += t.reused_gradient;
            s.reused_original_checks += t.reused_original_checks;
            s.topk_values += t.topk_values;
            s.topk_gradients += t.topk_gradients;
            s.self_cache_hits += t.self_cache_hits;
            s.self_cache_misses += t.self_cache_misses;
            s.self_cache_admissions += t.self_cache_admissions;
            s.self_cache_bypasses += t.self_cache_bypasses;
            s.self_motion_checks += t.self_motion_checks;
            s.self_motion_hits += t.self_motion_hits;
            s.environment_motion_checks+=t.environment_motion_checks;
            s.environment_motion_links+=t.environment_motion_links;
            s.sdk_jacobian_calls += t.sdk_jacobian_calls;
            s.fk += t.fk;
            s.selection += t.selection;
            s.spatial += t.spatial;
            s.self += t.self;
            s.total += t.total;
            s.max_environment_rows = std::max(s.max_environment_rows, t.max_environment_rows);
            s.max_self_rows = std::max(s.max_self_rows, t.max_self_rows);
            evaluations += worker->geometry->coarse_cache.statistics.evaluated_spheres;
            gradients += worker->geometry->coarse_cache.statistics.gradient_queries;
            for (const auto& cache : worker->geometry->group_cache)
            {
                evaluations += cache.statistics.evaluated_spheres;
                gradients += cache.statistics.gradient_queries;
                support_reuses += cache.statistics.reused_stencils;
            }
        }
        evaluations += s.topk_values;
        gradients += s.topk_gradients;
        const auto worker_counts = workerQueryCounts();
        return {{"pose_queries", s.queries},
                {"query_hedge_us", pool_->request.value("query_hedge_us",0)},
                {"hedged_queries", pool_->hedged_queries},
                {"batches_with_pending_callbacks", pool_->batches_with_pending_callbacks},
                {"query_callback_scope",pool_->owned_executor ? "owned batch inputs; first complete per-pose result; late duplicate drained at diagnostics/destruction" : "all admitted callbacks complete before return"},
                {"critical_query_timing_scope",pool_->owned_executor ? "sum of winning tasks on last-publishing lane; caller timing includes its losing duplicates; detailed totals include drained callbacks" : "whole last-finishing admitted lane"},
                {"clearance_only_queries", s.validations},
                {"clearance_validation", impl_->clearance_validation},
                {"candidate_rows_below_m",impl_->candidate_rows_below_m},
                {"adaptive_candidate_row_choices",impl_->adaptive_row_choices},
                {"fused_queries", impl_->fused_queries},
                {"fixed_query_selection", impl_->fixed_selection},
                {"reuse_supports", impl_->fused_workspace.front().reuse_supports},
                {"cell_support_cache", impl_->cell_supports ? impl_->cell_supports->capacity() : 0},
                {"cell_support_hits", cell_hits}, {"cell_support_misses", cell_misses},
                {"cell_support_stores", cell_stores}, {"cell_support_invalidations", cell_invalidations},
                {"seeded_selection", impl_->fused_workspace.front().seeded_selection},
                {"vector_supports", impl_->fused_workspace.front().vector_supports},
                {"prefetch_bounds", impl_->fused_workspace.front().prefetch_bounds},
                {"lazy_supports", impl_->fused_workspace.front().lazy_supports},
                {"tiled_controls", pool_->request.value("tiled_controls",std::string{})},
                {"worker_cpu_affinity", pool_->worker_cpus},
                {"query_thread_timing", pool_->thread_timing},
                {"support_reuses", support_reuses},
                {"shua_global_queries", global_queries},
                {"self_backend", impl_->use_shua ? "shua" : "mora"},
                {"compact_self_keys", impl_->compact_self_keys},
                {"self_constraint_representation",
                 impl_->use_shua ? "one_minimum_per_enabled_link_pair" : "mora_convex_contacts"},
                {"self_pair_inventory", self_pairs},
                {"shua_pair_queries", shua_queries},
                {"self_validation_bound",impl_->self_validation_bound},
                {"self_validation_bound_queries",self_bound_queries},
                {"self_validation_bound_certificates",self_bound_certificates},
                {"self_motion_certificate",impl_->self_motion_certificate},
                {"self_motion_slots",pool_->self_motion_slots.size()},
                {"self_motion_checks",s.self_motion_checks},
                {"self_motion_hits",s.self_motion_hits},
                {"environment_motion_certificate",impl_->environment_motion_certificate},
                {"environment_motion_slots",pool_->environment_motion_slots.size()},
                {"environment_motion_checks",s.environment_motion_checks},
                {"environment_motion_links",s.environment_motion_links},
                {"field_gradient_bound",impl_->field_gradient_bound},
                {"environment_validation_bound",impl_->environment_validation_bound},
                {"environment_validation_bound_queries",environment_bound_queries},
                {"environment_validation_bound_certificates",environment_bound_certificates},
                {"shua_sphere_checks", shua_checks},
                {"shua_witness_changes", witness_changes},
                {"shua_tree_refits", tree_refits},
                {"shua_group_batches", group_batches},
                {"shua_sphere_node_tests", sphere_node_tests},
                {"shared_shua", pool_->request.value("shared_shua", true)},
                {"shua_minimum_kernel", pool_->request.value("shua_minimum_kernel", false)},
                {"shua_paired_bounds", pool_->request.value("shua_paired_bounds", false)},
                {"shua_scalar_refit", pool_->request.value("shua_scalar_refit", false)},
                {"shua_sah_bvh", pool_->request.value("shua_sah_bvh", false)},
                {"shua_sphere_bounds", pool_->request.value("shua_sphere_bounds", false)},
                {"shua_tight_spheres", pool_->request.value("shua_tight_spheres", false)},
                {"shua_near_first", pool_->request.value("shua_near_first", false)},
                {"shua_lazy_world", pool_->request.value("shua_lazy_world", false)},
                {"shua_fused_centers", pool_->request.value("shua_fused_centers", false)},
                {"shua_world_node_updates",world_node_updates},
                {"dense_field_evaluation",pool_->request.value("dense_field_evaluation",false)},
                {"vector_field_gradient",pool_->request.value("vector_field_gradient",false)},
                {"vector_field_weights",pool_->request.value("vector_field_weights",false)},
                {"prefetch_supports",pool_->request.value("prefetch_supports",false)},
                {"aligned_support_rows",pool_->request.value("aligned_support_rows",false)},
                {"uniform_cap_tiles",pool_->request.value("uniform_cap_tiles",false)},
                {"kinematics_only",pool_->request.value("kinematics_only",false)},
                {"pose_jacobians",pool_->request.value("pose_jacobians",false)},
                {"vector_sphere_centers",pool_->request.value("vector_sphere_centers",false)},
                {"relative_self_jacobians",pool_->request.value("relative_self_jacobians",false)},
                {"field_detail_timing",pool_->request.value("field_detail_timing",true)},
                {"environment_ordered_minimum",pool_->request.value("environment_ordered_minimum",false)},
                {"environment_witness_seed",pool_->request.value("environment_witness_seed",false)},
                {"single_minimum_seed",pool_->request.value("single_minimum_seed",false)},
                {"environment_direct_affine",pool_->request.value("environment_direct_affine",false)},
                {"environment_world_planes",pool_->request.value("environment_world_planes",false)},
                {"environment_compact_keys",pool_->request.value("environment_compact_keys",false)},
                {"environment_affine_bounds",pool_->request.value("environment_affine_bounds",false)},
                {"affine_patch_count",impl_->affine_bounds?impl_->affine_bounds->patches.size():0},
                {"affine_storage_bytes",impl_->affine_bounds?impl_->affine_bounds->patches.size()*sizeof(method05::experiment::AffineFieldBounds::Patch):0},
                {"affine_checked_coefficients",impl_->affine_bounds?impl_->affine_bounds->checked_coefficients:0},
                {"batch_snapshot_check",pool_->request.value("batch_snapshot_check",false)},
                {"field_bound_seconds",field_bounds},{"field_support_seconds",field_supports},{"field_value_seconds",field_values},
                {"field_gradient_seconds",field_gradients},{"field_seed_seconds",field_seed},{"field_candidate_seconds",field_candidates},
                {"shua_placement_seconds", placement_time},
                {"shua_packing_seconds", packing_time},
                {"shua_kernel_seconds", search_time},
                {"self_numeric_guard_m", impl_->use_shua ? ShuaSelfCollision::kDistanceGuardM : 0},
                {"reuse_kinematics", impl_->reuse_kinematics},
                {"reuse_self_rows", impl_->reuse_self_rows},
                {"self_cache_hits", s.self_cache_hits},
                {"self_cache_misses", s.self_cache_misses},
                {"self_cache_admission", impl_->self_cache_admission},
                {"self_cache_admissions", s.self_cache_admissions},
                {"self_cache_bypasses", s.self_cache_bypasses},
                {"prefix_jacobians", impl_->prefix_jacobians},
                {"borrow_jacobians", impl_->borrow_jacobians},
                {"inplace_rows", impl_->inplace_rows},
                {"prefix_sdk_jacobian_calls", s.sdk_jacobian_calls},
                {"constraint_representation", impl_->group_minima ? "per_link_nearest_k" : "per_sphere_affine_rows"},
                {"rows_per_link", impl_->rows_per_link},
                {"query_workers", pool_->count},
                {"initialized_query_workers", pool_->workers.size()},
                {"query_pool_initializations", pool_->initializations},
                {"query_chunk_size", pool_->chunk_size},
                {"query_dynamic_schedule", pool_->dynamic_schedule},
                {"query_task_completion", pool_->task_completion},
                {"query_caller_participates", pool_->caller_participates},
                {"query_affinity_cpus",pool_->worker_cpus},
                {"query_wait_spin_us",pool_->request.value("query_wait_spin_us",0)},
                {"query_worker_spin_us",pool_->request.value("query_worker_spin_us",0)},
                {"query_spin_completions",pool_->spin_completions},
                {"query_parked_batches",pool_->parked_batches},
                {"validation_clearance_kind",impl_->environment_validation_bound || impl_->self_validation_bound ||
                    impl_->self_motion_certificate || impl_->environment_motion_certificate
                    ? "conservative_lower_bound_or_complete_minimum" : "complete_minimum"},
                {"caller_jobs", pool_->timing.caller_jobs},
                {"caller_work_seconds", pool_->timing.caller_work},
                {"caller_cpu_seconds", pool_->timing.caller_cpu},
                {"thread_counter_scope", "geometry switch/fault totals exclude caller; main thread includes caller"},
                {"skipped_workers", pool_->timing.skipped_workers},
                {"idle_barrier_batches", pool_->timing.idle_barrier_batches},
                {"temporal_bounds", !impl_->temporal_cache.empty() && impl_->fused_queries},
                {"temporal_queries", temporal_queries},
                {"temporal_improved_bounds", temporal_bounds},
                {"temporal_extra_guard_m", 1e-9},
                {"worker_timings", worker_timings},
                {"batch_finish_spread_seconds", pool_->finish_spread},
                {"field_shift_m", impl_->shift},
                {"asset_distance_lower_shift_m", impl_->manifest.at("lower_estimate_shift_m")},
                {"field_shift_scope", "positive_clearance_threshold; not a global signed-distance lower bound"},
                {"worker_threads_started", pool_->executor ? pool_->count-int(pool_->caller_participates) : 0},
                {"batch_count", pool_->batches},
                {"batch_wall_seconds", pool_->batch_wall},
                {"maximum_environment_rows_per_pose", s.max_environment_rows},
                {"maximum_self_rows_per_pose", s.max_self_rows},
                {"self_row_capacity", impl_->self_capacity},
                {"worker_full_scene_queries", worker_counts.full_scene},
                {"worker_self_queries", worker_counts.self_only},
                {"topk_additional_values", s.topk_values},
                {"moving_spheres", impl_->balls.size()},
                {"fixed_base_spheres", impl_->fixed_base_spheres},
                {"considered_spheres", s.considered},
                {"pruned_spheres", s.pruned},
                {"exact_spheres", s.exact},
                {"environment_query_model", "corrected_cubic_bspline_and_robot_spheres"},
                {"domain_rejections", s.fallbacks},
                {"fk_seconds", s.fk},
                {"selection_seconds", s.selection},
                {"near_original_refinements", s.refinements},
                {"original_geometry_retries", s.original_retries},
                {"reused_original_geometry_checks", s.reused_original_checks},
                {"global_min_value_evaluations", evaluations},
                {"global_min_gradient_evaluations", gradients},
                {"reused_minimum_gradients", s.reused_gradient},
                {"total_query_seconds", s.total},
                {"last_environment_lower_m",
                 std::isfinite(s.last_environment_lower) ? Json(s.last_environment_lower) : Json(nullptr)},
                {"spatial_query_seconds", s.spatial},
                {"self_or_fallback_seconds", s.self}};
    }
    void BsplineProvider::resetStatistics()
    {
        if (pool_->owned_executor) pool_->owned_executor->drain();
        impl_->adaptive_row_choices=0;
        pool_->hedged_queries = pool_->batches_with_pending_callbacks = 0;
        const auto reset_self = [](Impl& implementation)
        {
            if (implementation.cell_supports) implementation.cell_supports->resetStatistics();
            implementation.global_workspace.validation_bound_queries=implementation.global_workspace.validation_bound_certificates=0;
            for (auto& slot : implementation.temporal_cache)
                for (auto& cache : slot) cache.queries = cache.improved_bounds = 0;
            if (!implementation.shua_self) return;
            implementation.shua_self->validation_bound_queries=implementation.shua_self->validation_bound_certificates=0;
            implementation.shua_self->sphere_bounds.checks=implementation.shua_self->sphere_bounds.node_tests=0;
            implementation.shua_self->sphere_bounds.world_node_updates=0;
            implementation.shua_self->queries = implementation.shua_self->checks =
                implementation.shua_self->witness_changes = implementation.shua_self->global_queries =
                    implementation.shua_self->tree_refits = implementation.shua_self->group_batches = 0;
            implementation.shua_self->placement_seconds = implementation.shua_self->packing_seconds =
                implementation.shua_self->kernel_seconds = 0;
        };
        reset_self(*impl_);
        impl_->stats = {};
        impl_->coarse_cache.statistics = {};
        for (auto& cache : impl_->group_cache) cache.statistics = {};
        pool_->batch_wall = 0;
        pool_->batches = 0;
        pool_->spin_completions=pool_->parked_batches=0;
        pool_->finish_spread = 0;
        pool_->timing = {};
        for (auto& worker : pool_->workers)
        {
            worker->completed_jobs = 0;
            worker->work_seconds = worker->wake_seconds = worker->finish_seconds = worker->maximum_finish_seconds =
                worker->last_finish_seconds = 0;
            reset_self(*worker->geometry);
            worker->geometry->stats = {};
            worker->geometry->coarse_cache.statistics = {};
            for (auto& cache : worker->geometry->group_cache) cache.statistics = {};
        }
    }
    const std::vector<Eigen::Vector3d>& BsplineProvider::centers() const { return impl_->centers; }
    void BsplineProvider::originalGeometryFallback() noexcept { ++impl_->stats.original_retries; }
    void BsplineProvider::originalGeometryCacheHits(int count) noexcept
    {
        impl_->stats.reused_original_checks += count;
    }
}  // namespace microi_mpc::experiment
