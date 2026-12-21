/********************************************************************************
Copyright (c) 2016, TRACLabs, Inc.
All rights reserved.

Redistribution and use in source and binary forms, with or without modification,
 are permitted provided that the following conditions are met:

    1. Redistributions of source code must retain the above copyright notice,
       this list of conditions and the following disclaimer.

    2. Redistributions in binary form must reproduce the above copyright notice,
       this list of conditions and the following disclaimer in the documentation
       and/or other materials provided with the distribution.

    3. Neither the name of the copyright holder nor the names of its contributors
       may be used to endorse or promote products derived from this software
       without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT,
INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE
OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED
OF THE POSSIBILITY OF SUCH DAMAGE.
********************************************************************************/

#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/chainiksolverpos_nr_jl.hpp>
#include <rclcpp/rclcpp.hpp>
#include <trac_ik/trac_ik.hpp>

namespace
{
double fRand(double min, double max)
{
  double f = static_cast<double>(rand()) / RAND_MAX;
  return min + f * (max - min);
}

double secondsSince(const std::chrono::steady_clock::time_point& start)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}
}  // namespace

void test(const rclcpp::Node::SharedPtr& node, int num_samples, const std::string& chain_start,
          const std::string& chain_end, double timeout, const std::string& urdf_param)
{
  const auto logger = node->get_logger();
  double eps = 1e-5;

  // This constructor parses the URDF held in the node parameter urdf_param
  // into the needed KDL structures.  We then pull these out to compare
  // against the KDL IK solver.
  TRAC_IK::TRAC_IK tracik_solver(node, chain_start, chain_end, urdf_param, timeout, eps);

  KDL::Chain chain;
  KDL::JntArray ll, ul;  // lower joint limits, upper joint limits

  if (!tracik_solver.getKDLChain(chain))
  {
    RCLCPP_ERROR(logger, "There was no valid KDL chain found");
    return;
  }

  if (!tracik_solver.getKDLLimits(ll, ul))
  {
    RCLCPP_ERROR(logger, "There were no valid KDL joint limits found");
    return;
  }

  assert(chain.getNrOfJoints() == ll.data.size());
  assert(chain.getNrOfJoints() == ul.data.size());

  RCLCPP_INFO(logger, "Using %d joints", chain.getNrOfJoints());

  // Set up KDL IK
  KDL::ChainFkSolverPos_recursive fk_solver(chain);  // Forward kin. solver
  KDL::ChainIkSolverVel_pinv vik_solver(chain);      // PseudoInverse vel solver
  KDL::ChainIkSolverPos_NR_JL kdl_solver(chain, ll, ul, fk_solver, vik_solver, 1, eps);  // Joint Limit Solver
  // 1 iteration per solve (will wrap in timed loop to compare with TRAC-IK)

  // Create Nominal chain configuration midway between all joint limits
  KDL::JntArray nominal(chain.getNrOfJoints());
  for (unsigned int j = 0; j < nominal.data.size(); j++)
    nominal(j) = (ll(j) + ul(j)) / 2.0;

  // Create desired number of valid, random joint configurations
  std::vector<KDL::JntArray> JointList;
  KDL::JntArray q(chain.getNrOfJoints());
  for (int i = 0; i < num_samples; i++)
  {
    for (unsigned int j = 0; j < ll.data.size(); j++)
      q(j) = fRand(ll(j), ul(j));
    JointList.push_back(q);
  }

  KDL::JntArray result;
  KDL::Frame end_effector_pose;
  int rc;

  double total_time = 0;
  int success = 0;

  RCLCPP_INFO_STREAM(logger, "*** Testing KDL with " << num_samples << " random samples");

  for (int i = 0; i < num_samples; i++)
  {
    fk_solver.JntToCart(JointList[i], end_effector_pose);
    double elapsed = 0;
    result = nominal;  // start with nominal
    const auto start_time = std::chrono::steady_clock::now();
    do
    {
      q = result;  // when iterating start with last solution
      rc = kdl_solver.CartToJnt(q, end_effector_pose, result);
      elapsed = secondsSince(start_time);
    } while (rc < 0 && elapsed < timeout);
    total_time += elapsed;
    if (rc >= 0)
      success++;
  }

  RCLCPP_INFO_STREAM(logger, "KDL found " << success << " solutions (" << 100.0 * success / num_samples
                     << "%) with an average of " << total_time / num_samples << " secs per sample");

  total_time = 0;
  success = 0;

  RCLCPP_INFO_STREAM(logger, "*** Testing TRAC-IK with " << num_samples << " random samples");

  for (int i = 0; i < num_samples; i++)
  {
    fk_solver.JntToCart(JointList[i], end_effector_pose);
    const auto start_time = std::chrono::steady_clock::now();
    rc = tracik_solver.CartToJnt(nominal, end_effector_pose, result);
    total_time += secondsSince(start_time);
    if (rc >= 0)
      success++;
  }

  RCLCPP_INFO_STREAM(logger, "TRAC-IK found " << success << " solutions (" << 100.0 * success / num_samples
                     << "%) with an average of " << total_time / num_samples << " secs per sample");
}

int main(int argc, char** argv)
{
  srand(1);
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("ik_tests");

  int num_samples = node->declare_parameter("num_samples", 1000);
  std::string chain_start = node->declare_parameter("chain_start", std::string(""));
  std::string chain_end = node->declare_parameter("chain_end", std::string(""));
  double timeout = node->declare_parameter("timeout", 0.005);
  std::string urdf_param = node->declare_parameter("urdf_param", std::string("robot_description"));

  if (chain_start.empty() || chain_end.empty())
  {
    RCLCPP_FATAL(node->get_logger(), "Missing chain info: set the chain_start and chain_end parameters");
    rclcpp::shutdown();
    return -1;
  }

  if (num_samples < 1)
    num_samples = 1;

  test(node, num_samples, chain_start, chain_end, timeout, urdf_param);

  rclcpp::shutdown();
  return 0;
}
