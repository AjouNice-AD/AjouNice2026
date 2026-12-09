#ifndef MPC_LATERAL_CONTROLLER__PACEJKA_HPP_
#define MPC_LATERAL_CONTROLLER__PACEJKA_HPP_

#include <optional>

namespace mpc_lateral_controller
{

struct PacejkaParameters
{
  double b_per_rad{0.0};
  double c{0.0};
  double d_n{0.0};
  double e{0.0};
  double min_slip_rad{0.0};
  double max_slip_rad{0.0};

  double zeroSlipStiffness() const {return b_per_rad * c * d_n;}
};

namespace detail
{

struct TireForceSample
{
  double force;
  double slope;
};

class PacejkaTireForce
{
public:
  explicit PacejkaTireForce(const PacejkaParameters & parameters);
  std::optional<TireForceSample> at(double slip_rad) const;

private:
  const PacejkaParameters parameters_;
  const double stiffness_nprad_;
};

}  // namespace detail
}  // namespace mpc_lateral_controller

#endif  // MPC_LATERAL_CONTROLLER__PACEJKA_HPP_
