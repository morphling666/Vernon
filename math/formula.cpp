#include "integrate.h"

namespace Vernon {
namespace Symbolic {

Expression Equation::integrate(const Symbol &s) {
    return Expression(std::make_shared<Equation>(Integrate::integrate(lhs, s), Integrate::integrate(rhs, s)));
}

} // namespace Symbolic
} // namespace Vernon