#include <microi_mpc/collision/collision_query.h>

#include <iostream>
#include <random>

using namespace microi_mpc;
int main(int argc,char** argv)
{
    try
    {
        if (argc!=2) throw std::runtime_error("usage: prefix_jacobian_checks SCENE_DIRECTORY");
        collision::SceneLoaderOptions options;
        options.load_flange_tools = false;
        auto scene = collision::SceneLoader::load(argv[1],0,options);
        if (!scene) throw std::runtime_error(scene.message);
        auto robot = scene.value.robot;
        if (robot->GetDOF()!=6 || !robot->GetBaseTransform().matrix().isApprox(mora::SE3::Identity().matrix(),0) ||
            !robot->GetUserFrame().matrix().isApprox(mora::SE3::Identity().matrix(),0))
            throw std::runtime_error("prefix fixture requires identity-frame six-axis chain");
        const auto limits = robot->GetJointLimits();
        std::mt19937_64 random(1001);
        std::uniform_real_distribution<double> uniform(0,1);
        double matrix_error = 0,point_error = 0;
        const mora::Vector3 zero = mora::Vector3::Zero();
        for (int sample=0;sample<500;++sample)
        {
            mora::JointArray q(6);
            for (int j=0;j<6;++j) q[j] = sample == 0 ? 0 :
                limits.first[j]+(limits.second[j]-limits.first[j])*uniform(random);
            const auto end = robot->ComputeJacobian(q,6,&zero);
            if (end.rows()!=6 || end.cols()!=6 || !end.allFinite()) throw std::runtime_error("invalid end Jacobian");
            for (int link=1;link<=6;++link)
            {
                mora::Jacobian prefix = mora::Jacobian::Zero(6,6);
                prefix.leftCols(link) = end.leftCols(link);
                const auto expected = robot->ComputeJacobian(q,link,&zero);
                matrix_error = std::max(matrix_error,(prefix-expected).cwiseAbs().maxCoeff());
                mora::Vector3 local{.1*(uniform(random)-.5),.1*(uniform(random)-.5),.1*(uniform(random)-.5)};
                const mora::Vector3 world = robot->ComputeFK(q,link)*local;
                for (int j=0;j<6;++j)
                {
                    auto plus = q,minus = q;
                    plus[j] += 1e-6;
                    minus[j] -= 1e-6;
                    const mora::Vector3 derivative =
                        (robot->ComputeFK(plus,link)*local-robot->ComputeFK(minus,link)*local)/2e-6;
                    const mora::Vector3 analytic = prefix.block<3,1>(3,j)+prefix.block<3,1>(0,j).cross(world);
                    point_error = std::max(point_error,(derivative-analytic).cwiseAbs().maxCoeff());
                }
            }
        }
        if (matrix_error>1e-11 || point_error>1e-7) throw std::runtime_error("prefix SDK/finite difference mismatch");
        std::cout << "500 poses, 3000 full Jacobian comparisons and 18000 point derivatives passed; errors "
                  << matrix_error << ", " << point_error << '\n';
    }
    catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
