#include "basic.h"
#include "ompl_path.h"

int main() {
  std::shared_ptr<OMPLPath> ompl_path_ptr_ = std::make_shared<OMPLPath>();
  ompl_path_ptr_->SetStart(0.0131697, 0.225916, 0.765662, 0., 0., 0., 1.);
  ompl_path_ptr_->SetGoal(0.4, 0., 0.8, 0., 0., 0., 1.);
  ompl_path_ptr_->Plan();
  std::vector<Eigen::Matrix<float, 7, 1>> poses = ompl_path_ptr_->GetPoseVector();

  return 0;
}