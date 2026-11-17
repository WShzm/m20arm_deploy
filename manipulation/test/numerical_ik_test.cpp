#include "arm_numerical_ik.h"
#include "basic.h"
#include <trac_ik/trac_ik.hpp>

#include <kdl/chainiksolverpos_nr_jl.hpp>
#include <kdl/chain.hpp>
#include <kdl/chainfksolver.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/frames_io.hpp>

double fRand(double min, double max)
{
  double f = (double)rand() / RAND_MAX;
  return min + f * (max - min);
}

void test(double num_samples, std::string chain_start, std::string chain_end, double timeout, std::string urdf_param)
{
  double eps = 1e-5;

  // This constructor parses the URDF loaded in rosparm urdf_param into the
  // needed KDL structures.  We then pull these out to compare against the KDL
  // IK solver.
  TRAC_IK::TRAC_IK tracik_solver(chain_start, chain_end, urdf_param, timeout, eps);

  KDL::Chain chain;
  KDL::JntArray ll, ul; // lower joint limits, upper joint limits

  bool valid = tracik_solver.getKDLChain(chain);
  if (!valid)
  {
    printf("There was no valid KDL chain found!");
    return;
  }
  valid = tracik_solver.getKDLLimits(ll, ul);
  if (!valid)
  {
    printf("There were no valid KDL joint limits found!");
    return;
  }
  assert(chain.getNrOfJoints() == ll.data.size());
  assert(chain.getNrOfJoints() == ul.data.size());
  printf("Using %d joints\n", chain.getNrOfJoints());

  // Set up KDL IK
  KDL::ChainFkSolverPos_recursive fk_solver(chain);                                     // Forward kin. solver
  KDL::ChainIkSolverVel_pinv vik_solver(chain);                                         // PseudoInverse vel solver
  KDL::ChainIkSolverPos_NR_JL kdl_solver(chain, ll, ul, fk_solver, vik_solver, 1, eps); // Joint Limit Solver
  // 1 iteration per solve (will wrap in timed loop to compare with TRAC-IK)

  // Create Nominal chain configuration midway between all joint limits
  KDL::JntArray nominal(chain.getNrOfJoints());

  for (uint j = 0; j < nominal.data.size(); j++)
  {
    nominal(j) = (ll(j) + ul(j)) / 2.0;
  }

  // Create desired number of valid, random joint configurations
  std::vector<KDL::JntArray> JointList;
  KDL::JntArray q(chain.getNrOfJoints());

  for (uint i = 0; i < num_samples; i++)
  {
    for (uint j = 0; j < ll.data.size(); j++)
    {
      q(j) = fRand(ll(j), ul(j));
    }
    JointList.push_back(q);
  }

  boost::posix_time::ptime start_time;
  boost::posix_time::time_duration diff;

  KDL::JntArray result;
  KDL::Frame end_effector_pose;
  int rc;

  double total_time = 0;
  uint success = 0;

  std::cout << "*** Testing KDL with " << num_samples << " random samples" << std::endl;

  for (uint i = 0; i < num_samples; i++)
  {
    fk_solver.JntToCart(JointList[i], end_effector_pose);
    double elapsed = 0;
    result = nominal; // start with nominal
    start_time = boost::posix_time::microsec_clock::local_time();
    do
    {
      q = result; // when iterating start with last solution
      rc = kdl_solver.CartToJnt(q, end_effector_pose, result);
      diff = boost::posix_time::microsec_clock::local_time() - start_time;
      elapsed = diff.total_nanoseconds() / 1e9;
    } while (rc < 0 && elapsed < timeout);
    total_time += elapsed;
    if (rc >= 0)
      success++;

    if (int((double)i / num_samples * 100) % 10 == 0)
      std::cout << int((i) / num_samples * 100) << "\% done" << std::endl;
  }

  std::cout << "KDL found " << success << " solutions (" << 100.0 * success / num_samples << "\%) with an average of " << total_time / num_samples
            << " secs per sample" << std::endl;

  total_time = 0;
  success = 0;

  std::cout << "*** Testing TRAC-IK with " << num_samples << " random samples" << std::endl;

  for (uint i = 0; i < num_samples; i++)
  {
    fk_solver.JntToCart(JointList[i], end_effector_pose);
    double elapsed = 0;
    start_time = boost::posix_time::microsec_clock::local_time();
    rc = tracik_solver.CartToJnt(nominal, end_effector_pose, result);
    diff = boost::posix_time::microsec_clock::local_time() - start_time;
    elapsed = diff.total_nanoseconds() / 1e9;
    total_time += elapsed;
    if (rc >= 0)
      success++;

    if (int((double)i / num_samples * 100) % 10 == 0)
      std::cout << int((i) / num_samples * 100) << "\% done" << std::endl;
  }

  std::cout << "TRAC-IK found " << success << " solutions (" << 100.0 * success / num_samples << "\%) with an average of " << total_time / num_samples
            << " secs per sample" << std::endl;
}

int main(int argc, char const *argv[])
{
  // std::string urdf_path = "/home/ysc/workspace/deep_deploy/model/cr1b_left_arm/urdf/cr1b_left_arm.urdf";
  // std::shared_ptr<ArmNumericalIK> numerical_ik_ptr = nullptr;
  // numerical_ik_ptr = std::make_shared<ArmNumericalIK>(urdf_path);

  int num_samples = 1000;
  double timeout = 0.005;
  const double eps = 1e-5;
  std::string chain_start = "base_link";
  std::string chain_end = "tool";
  std::string urdf_param = "/home/ysc/real/deep_grasp/model/piper/urdf/piper.urdf";
  test(num_samples, chain_start, chain_end, timeout, urdf_param);

  return 0;
}
