#include "ipopt_solver.h"
#include "coin-or/IpSparseSymLinearSolverInterface.hpp"
#include "coin-or/IpSymLinearSolver.hpp"
using namespace Ipopt;

namespace vernon {

namespace {

struct ResultCache {
    ResultCache() = default;
    ResultCache(size_t x_size, size_t result_size, size_t grad_size, size_t hessian_size = 0) {
        // The choice of infinity as the default value below is arbitrary.
        x.resize(x_size, std::numeric_limits<double>::infinity());
        result.resize(result_size, std::numeric_limits<double>::infinity());
        grad.resize(grad_size, std::numeric_limits<double>::infinity());
        hessian.resize(hessian_size, std::numeric_limits<double>::infinity());
    }

    /// \param n The size of the array located at \param x_in.
    bool isSameX(Ipopt::Index n, const Ipopt::Number *x_in) {
        VERNON_EXPECT(n == static_cast<Index>(x.size()), "x size length does not match, expect {}, but got {}.",
                      x.size(), n);
        return !std::memcmp(x.data(), x_in, x.size() * sizeof(Number));
    }

    // Sugar to copy an IPOPT bare array into `x`.
    void setX(const Ipopt::Index n, const Ipopt::Number *x_arg) {
        VERNON_EXPECT(n == static_cast<Index>(x.size()), "x size length does not match, expect {}, but got {}.",
                      x.size(), n);
        grad_valid = false;
        if (n == 0) {
            return;
        }
        std::memcpy(x.data(), x_arg, n * sizeof(Number));
    }

    // Sugar to copy one of our member fields into an IPOPT bare array.
    static void extract(const std::vector<Ipopt::Number> &cache_data, const Ipopt::Index dest_size,
                        Ipopt::Number *dest) {
        VERNON_EXPECT(static_cast<Index>(cache_data.size()) == dest_size,
                      "cache data length does not match, dest size {}, but cache size {}.", dest_size,
                      cache_data.size());
        if (dest_size == 0) {
            return;
        }
        // DRAKE_ASSERT(dest != nullptr);
        std::memcpy(dest, cache_data.data(), dest_size * sizeof(Number));
    }
    std::vector<Ipopt::Number> x;
    std::vector<Ipopt::Number> result;
    std::vector<Ipopt::Number> grad;
    std::vector<Ipopt::Number> hessian;
    bool grad_valid{false};
    bool hessian_valid{false};
};

class NonlinearProblem : public TNLP {
private:
    const MathematicalProgram *prog_;
    MathematicalProgramResult *result_;

    ResultCache cost_cache_;
    ResultCache constraint_cache_;

    Eigen::VectorXd initial_guess_;

    bool enable_hessian_{false};

    int nonzero_jacobian_num_{0};
    int nonzero_hessian_num_{0};

    int var_num_{0};
    int equality_num_{0};
    // inequlity constraint
    int inequality_num_{0};

public:
    NonlinearProblem(const MathematicalProgram *prog, MathematicalProgramResult *result, Eigen::VectorXd initial_guess,
                     bool enable_hessian = false)
        : prog_(prog), result_(result), initial_guess_(std::move(initial_guess)), var_num_(prog_->num_vars()),
          enable_hessian_(enable_hessian) {

        int cost_nonzero_hessian_num = 0;
        for (auto const &binding : prog_->getAllCosts()) {
            cost_nonzero_hessian_num += binding.evaluator()->hessianSparsity().value_or(0);
        }

        int costraint_nonzero_hessian_num = 0;
        /// TODO: add more constraint types
        for (const auto &binding : prog_->generic_constraints()) {
            parseConstraint(binding);
        }
        for (const auto &binding : prog_->linear_constraints()) {
            parseConstraint(binding);
        }
        for (const auto &binding : prog_->linear_equality_constraints()) {
            // explicit equality constraint
            const auto &evaluator = binding.evaluator();
            nonzero_jacobian_num_ += evaluator->gradientSparsity();
            costraint_nonzero_hessian_num += evaluator->hessianSparsity().value_or(0);
            equality_num_ += evaluator->num_constraints();
        }

        nonzero_hessian_num_ = cost_nonzero_hessian_num + costraint_nonzero_hessian_num;

        cost_cache_ = ResultCache(var_num_, 1, var_num_, cost_nonzero_hessian_num);
        constraint_cache_ = ResultCache(var_num_, equality_num_ + inequality_num_, nonzero_jacobian_num_,
                                        costraint_nonzero_hessian_num);
    }

    // 返回问题规模信息
    bool get_nlp_info(Index &n, Index &m, Index &nnz_jac_g, Index &nnz_h_lag, IndexStyleEnum &index_style) override {
        n = var_num_;

        // 雅可比非零元素数（线性约束的雅可比是常数
        m = equality_num_ + inequality_num_;
        nnz_jac_g = nonzero_jacobian_num_;
        nnz_h_lag = nonzero_hessian_num_;

        // 海森矩阵非零元素数（二次目标函数的海森是Q
        if (!enable_hessian_) {
            nnz_h_lag = 0;
        }

        index_style = TNLP::C_STYLE; // C数组索引风格
        return true;
    }
    int getConstraintBounds(const Constraint &c, Number *lb, Number *ub) {
        const Eigen::VectorXd &lower_bound = c.lower_bound();
        const Eigen::VectorXd &upper_bound = c.upper_bound();
        for (int i = 0; i < c.num_constraints(); i++) {
            lb[i] = lower_bound(i);
            ub[i] = upper_bound(i);
        }

        return c.num_constraints();
    }
    // 设置变量边界
    bool get_bounds_info(Index n, Number *x_l, Number *x_u, Index m, Number *g_l, Number *g_u) override {
        // setup variable bounds
        for (int i = 0; i < var_num_; ++i) {
            x_l[i] = -std::numeric_limits<double>::infinity();
            x_u[i] = std::numeric_limits<double>::infinity();
        }
        for (auto const &binding : prog_->bounding_box_constraints()) {
            const auto &c = binding.evaluator();
            const auto &lower_bound = c->lower_bound();
            const auto &upper_bound = c->upper_bound();
            for (int k = 0; k < static_cast<int>(binding.getNumElements()); ++k) {
                const int idx = prog_->findDecisionVariableIndex(binding.variables()(k));
                x_l[idx] = std::max(lower_bound(k), x_l[idx]);
                x_u[idx] = std::min(upper_bound(k), x_u[idx]);
            }
        }
        // setup constraint bounds
        auto get_constraint_bounds = [](const Constraint &c, Number *lb, Number *ub) -> int {
            const Eigen::VectorXd &lower_bound = c.lower_bound();
            const Eigen::VectorXd &upper_bound = c.upper_bound();
            for (int i = 0; i < c.num_constraints(); i++) {
                lb[i] = lower_bound(i);
                ub[i] = upper_bound(i);
            }

            return c.num_constraints();
        };
        size_t constraint_idx = 0; // offset into g_l and g_u output arrays
        for (const auto &binding : prog_->generic_constraints()) {
            constraint_idx += get_constraint_bounds(*(binding.evaluator()), g_l + constraint_idx, g_u + constraint_idx);
        }
        for (const auto &binding : prog_->linear_constraints()) {
            constraint_idx += get_constraint_bounds(*(binding.evaluator()), g_l + constraint_idx, g_u + constraint_idx);
        }
        for (const auto &binding : prog_->linear_equality_constraints()) {
            constraint_idx += get_constraint_bounds(*(binding.evaluator()), g_l + constraint_idx, g_u + constraint_idx);
        }
        return true;
    }

    // 设置初始猜测值
    bool get_starting_point(Index n, bool init_x, Number *x, bool init_z, Number *z_L, Number *z_U, Index m,
                            bool init_lambda, Number *lambda) override {
        // 初始猜测设为变量下限和上限的平均值
        if (init_x) {
            for (Index i = 0; i < n; i++) {
                if (!std::isnan(initial_guess_[i])) {
                    x[i] = initial_guess_[i];
                } else {
                    x[i] = 0.0;
                }
            }
        }
        return true;
    }

    // 计算目标函数值
    bool eval_f(Index n, const Number *x, bool new_x, Number &obj_value) override {
        if (new_x || !cost_cache_.isSameX(n, x)) {
            evaluate_costs(x);
        }
        obj_value = cost_cache_.result[0];
        return true;
    }

    // 计算目标函数梯度
    bool eval_grad_f(Index n, const Number *x, bool new_x, Number *grad_f) override {
        if (new_x || !cost_cache_.isSameX(n, x)) {
            evaluate_costs(x);
        }
        ResultCache::extract(cost_cache_.grad, n, grad_f);
        return true;
    }

    // 计算约束函数值
    bool eval_g(Index n, const Number *x, bool new_x, Index m, Number *g) override {
        if (new_x || !constraint_cache_.isSameX(n, x)) {
            evaluate_constraints(x);
        }
        // evaluate constraints
        ResultCache::extract(constraint_cache_.result, m, g);
        return true;
    }

    // 计算雅可比矩阵（线性约束的雅可比是常数）
    bool eval_jac_g(Index n, const Number *x, bool new_x, Index m, Index nele_jac, Index *iRow, Index *jCol,
                    Number *values) override {
        if (values == NULL) {       // 仅填充结构
            int constraint_idx = 0; // Passed into GetGradientMatrix as
                                    // the starting row number for the
                                    // constraint being described.
            int grad_idx = 0;       // Offset into iRow, jCol output variables.
                                    // Incremented by the number of triplets
                                    // populated by each call to
                                    // GetGradientMatrix.
            for (const auto &binding : prog_->generic_constraints()) {
                grad_idx += get_gradient_matrix(*prog_, *(binding.evaluator()), binding.variables(), constraint_idx,
                                                iRow + grad_idx, jCol + grad_idx);
                constraint_idx += binding.evaluator()->num_constraints();
            }
            for (const auto &binding : prog_->linear_constraints()) {
                grad_idx += get_gradient_matrix(*prog_, *(binding.evaluator()), binding.variables(), constraint_idx,
                                                iRow + grad_idx, jCol + grad_idx);
                constraint_idx += binding.evaluator()->num_constraints();
            }
            for (const auto &binding : prog_->linear_equality_constraints()) {
                grad_idx += get_gradient_matrix(*prog_, *(binding.evaluator()), binding.variables(), constraint_idx,
                                                iRow + grad_idx, jCol + grad_idx);
                constraint_idx += binding.evaluator()->num_constraints();
            }
            return true;

        } else { // 填充数值
            // 计算实际雅可比值
            if (new_x || !constraint_cache_.grad_valid || !constraint_cache_.isSameX(n, x)) {
                evaluate_constraints(x);
            }

            ResultCache::extract(constraint_cache_.grad, nele_jac, values);
        }
        return true;
    }

    // 可选：提供海森矩阵结构（对于二次问题可优化）
    bool eval_h(Index n, const Number *x, bool new_x, Number obj_factor, Index m, const Number *lambda, bool new_lambda,
                Index nele_hess, Index *iRow, Index *jCol, Number *values) override {
        if (!enable_hessian_) {
            // no hessian, use default function
            return TNLP::eval_h(n, x, new_x, obj_factor, m, lambda, new_lambda, nele_hess, iRow, jCol, values);
        }
        if (values == NULL) {
            // 填充海森矩阵结构（Q的非零元素
            int idx = 0;
            for (auto const &binding : prog_->getAllCosts()) {
                Eigen::VectorXd ty(1);
                int num_v_variables = binding.getNumElements();
                auto evaluator = binding.evaluator();
                auto pattern = evaluator->hessianNonZeroPattern();
                const auto &hessian_pattern = pattern.value();
                int v_idx = prog_->findDecisionVariableIndex(binding.variables()[0]);
                for (int i = 0; i < hessian_pattern.size(); ++i) {
                    iRow[idx] = std::get<1>(hessian_pattern[i]);
                    jCol[idx] = std::get<2>(hessian_pattern[i]);
                }
            }
            return true;
        } else {
            if (new_x || !cost_cache_.hessian_valid || !cost_cache_.isSameX(n, x)) {
                evaluate_costs(x);
            }

            ResultCache::extract(cost_cache_.hessian, nele_hess, values);
        }
        return true;
    }

    // 处理最终解
    void finalize_solution(SolverReturn status, Index n, const Number *x, const Number *z_L, const Number *z_U, Index m,
                           const Number *g, const Number *lambda, Number obj_value, const IpoptData *ip_data,
                           IpoptCalculatedQuantities *ip_cq) override {
        std::cout << "\nSolution:" << std::endl;
        switch (status) {
        case Ipopt::SUCCESS: {
            result_->set_solution_result(SolutionResult::SolutionFound);
            break;
        }
        case Ipopt::STOP_AT_ACCEPTABLE_POINT: {
            // This case happens because the user requested more lenient solution
            // acceptability criteria so it is counted as solved.
            result_->set_solution_result(SolutionResult::SolutionFound);
            break;
        }
        case Ipopt::LOCAL_INFEASIBILITY: {
            result_->set_solution_result(SolutionResult::InfeasibleConstraints);
            break;
        }
        case Ipopt::DIVERGING_ITERATES: {
            result_->set_solution_result(SolutionResult::Unbounded);
            result_->set_optimal_cost(MathematicalProgram::UnboundedCost);
            break;
        }
        case Ipopt::MAXITER_EXCEEDED: {
            result_->set_solution_result(SolutionResult::IterationLimit);
            // vernon::log().VWarning("IPOPT terminated after exceeding the maximum iteration limit.  "
            //                        "Hint: Remember that IPOPT is an interior-point method "
            //                        "and performs badly if any variables are unbounded.");
            break;
        }
        default: {
            result_->set_solution_result(SolutionResult::SolverSpecificError);
            break;
        }
        }
        Eigen::Map<const Eigen::VectorXd> x_val(x, n);
        for (int i = 0; i < n; ++i) {
            std::cout << "x[" << i << "] = " << x[i] << std::endl;
        }
        result_->set_x_val(x_val);
        std::cout << "Objective value: " << obj_value << std::endl;
        result_->set_optimal_cost(obj_value);
    }

private:
    void evaluate_costs(const Number *x) {
        int n = var_num_;
        Eigen::VectorXd this_x;
        cost_cache_.setX(n, x);
        cost_cache_.result[0] = 0;
        cost_cache_.grad.assign(n, 0);
        int nonzero_idx = 0;
        if (enable_hessian_) {
            cost_cache_.hessian.assign(cost_cache_.hessian.size(), 0);
        }

        for (auto const &binding : prog_->getAllCosts()) {
            Eigen::VectorXd ty(1);
            int num_v_variables = binding.getNumElements();
            this_x.resize(num_v_variables);
            for (int i = 0; i < num_v_variables; ++i) {
                this_x(i) = x[prog_->findDecisionVariableIndex(binding.variables()(i))];
            }

            binding.evaluator()->eval(this_x, &ty);

            Eigen::VectorXd grad = binding.evaluator()->evalGradient(this_x);
            for (int i = 0; i < num_v_variables; ++i) {
                cost_cache_.grad[prog_->findDecisionVariableIndex(binding.variables()(i))] += grad(i);
            }

            cost_cache_.grad_valid = true;

            if (enable_hessian_) {
                auto he = binding.evaluator()->evalHessian(this_x);
                const Eigen::MatrixXd &hessian = he.value()[0];
                auto pattern = binding.evaluator()->hessianNonZeroPattern();
                const std::vector<std::tuple<int, int, int>> &hessian_pattern = pattern.value();
                for (int i = 0; i < hessian_pattern.size(); ++i) {
                    cost_cache_.hessian[nonzero_idx++] +=
                        hessian(std::get<1>(hessian_pattern[i]), std::get<2>(hessian_pattern[i]));
                }
                cost_cache_.hessian_valid = true;
            }

            cost_cache_.result[0] += ty(0);
        }
    }

    void evaluate_constraints(const Number *x) {
        int n = var_num_;
        int nnz_idx = 0;
        for (const auto &c : prog_->generic_constraints()) {
            fill_constraint_cache(c, x, nnz_idx);
        }
        for (const auto &c : prog_->linear_constraints()) {
            fill_constraint_cache(c, x, nnz_idx);
        }
        for (const auto &c : prog_->linear_equality_constraints()) {
            fill_constraint_cache(c, x, nnz_idx);
        }
        constraint_cache_.grad_valid = true;
    }
    template <typename C> void fill_constraint_cache(const Binding<C> &binding, const Number *x, int &nnz_idx) {
        int n = var_num_;
        int num_v_variables = binding.variables().rows();
        Eigen::VectorXd this_x(num_v_variables);
        for (int i = 0; i < num_v_variables; ++i) {
            this_x(i) = x[prog_->findDecisionVariableIndex(binding.variables()(i))];
        }
        const auto &evaluator = binding.evaluator();
        int m = evaluator->num_constraints();
        Eigen::VectorXd ty(evaluator->num_constraints());
        evaluator->eval(this_x, &ty);
        Eigen::MatrixXd grad = evaluator->evalGradient(this_x);
        auto pattern = evaluator->gradientNonZeroPattern();
        const std::vector<std::pair<int, int>> &nnz_pattern = pattern.value();
        for (int i = 0; i < nnz_pattern.size(); ++i) {
            constraint_cache_.grad[nnz_idx++] += grad(nnz_pattern[i].first, nnz_pattern[i].second);
        }
        // constraint_cache_.grad[idx++]
        /// TODO: enable constraint hessian for full newton
        // auto hessian = evaluator->evalHessian(this_x);
    }

    void evaluate_hessian(const Eigen::VectorXd &xvec, Number obj_factor, Index *iRow, Index *jCol) {
        Eigen::VectorXd this_x;
        Eigen::VectorXd grad = Eigen::VectorXd::Zero(prog_->num_vars());
        for (auto const &binding : prog_->getAllCosts()) {
            int num_v_variables = binding.getNumElements();
            this_x.resize(num_v_variables);
            for (int i = 0; i < num_v_variables; ++i) {
                this_x(i) = xvec(prog_->findDecisionVariableIndex(binding.variables()(i)));
            }

            Eigen::MatrixXd hessian = binding.evaluator()->evalHessian(this_x).value()[0];
            for (int i = 0; i < num_v_variables; ++i) {
                int index = prog_->findDecisionVariableIndex(binding.variables()(i));
            }
        }
    }
    size_t get_gradient_matrix(const MathematicalProgram &prog, const Constraint &c,
                               const Eigen::Ref<const VectorXDecisionVariable> &variables, Index constraint_idx,
                               Index *iRow, Index *jCol) {
        size_t grad_index = 0;

        const auto &nonzero_pattern = c.gradientNonZeroPattern();
        if (nonzero_pattern.has_value()) {
            for (const auto &[row, col] : nonzero_pattern.value()) {
                iRow[grad_index] = constraint_idx + row;
                jCol[grad_index] = prog.findDecisionVariableIndex(variables(col));
                grad_index++;
            }
        } else {
            for (int i = 0; i < static_cast<int>(c.num_constraints()); ++i) {
                for (int j = 0; j < variables.rows(); ++j) {
                    iRow[grad_index] = constraint_idx + i;
                    jCol[grad_index] = prog.findDecisionVariableIndex(variables(j));
                    grad_index++;
                }
            }
        }

        return grad_index;
    }

    template <typename C> void parseConstraint(const Binding<C> &binding) {
        // get sparsity info
        nonzero_jacobian_num_ += binding.evaluator()->gradientSparsity();
        nonzero_hessian_num_ += binding.evaluator()->hessianSparsity().value_or(0);

        std::unordered_set<size_t> equality_constraint;
        std::unordered_set<size_t> inequality_constraint;

        bool is_pure_inequality = true;
        const Eigen::VectorXd &lower_bound = binding.evaluator()->lower_bound();
        const Eigen::VectorXd &upper_bound = binding.evaluator()->upper_bound();
        for (size_t i = 0; i < static_cast<size_t>(lower_bound.size()); i++) {
            if (lower_bound(i) == upper_bound(i)) {
                equality_constraint.insert(i);
            } else {
                if ((lower_bound(i) != -std::numeric_limits<double>::infinity()) &&
                    (upper_bound(i) != std::numeric_limits<double>::infinity())) {
                    is_pure_inequality = false;
                }
                inequality_constraint.insert(i);
            }
        }

        if (equality_constraint.size()) {
            equality_num_ += equality_constraint.size();
        }

        if (inequality_constraint.size()) {
            inequality_num_ += inequality_constraint.size();
            // if (is_pure_inequality) {
            // } else {
            // }
        }
    }
};

} // namespace
IpoptSolver::IpoptSolver() : SolverBase(id(), &is_available) {}
IpoptSolver::~IpoptSolver() {}

SolverOptions IpoptSolver::defaultOptions() {
    SolverId solver_id = id();
    SolverOptions solver_options;
    // tolerance of convergence
    solver_options.setOption(solver_id, "tol", 1e-7);
    solver_options.setOption(solver_id, "max_iter", 100);
    // barrier param update policy
    solver_options.setOption(solver_id, "mu_strategy", "adaptive");
    // with hessian
    // solver_options.setOption(solver_id, "hessian_approximation", "exact");
    // L-BFGS
    solver_options.setOption(solver_id, "hessian_approximation", "limited-memory");
    return solver_options;
}

SolverId IpoptSolver::id() {
    static const SolverId singleton("Ipopt");
    return singleton;
}

bool IpoptSolver::is_available() { return true; }

void IpoptSolver::solveImpl(const MathematicalProgram &prog, const Eigen::VectorXd &initial_guess,
                            const SolverOptions *options, MathematicalProgramResult *result) const {
    // 创建Ipopt求解器
    SmartPtr<IpoptApplication> app = IpoptApplicationFactory();

    bool enable_hessian = true;
    // setup solver
    for (const auto &option : options->getOptions(id())) {
        if (std::holds_alternative<int>(option.second)) {
            app->Options()->SetIntegerValue(option.first, std::get<int>(option.second));
        } else if (std::holds_alternative<double>(option.second)) {
            app->Options()->SetNumericValue(option.first, std::get<double>(option.second));
        } else if (std::holds_alternative<std::string>(option.second)) {
            if (option.first == "hessian_approximation" && !prog.supportHessian()) {
                // force using no hessian algorithm
                app->Options()->SetStringValue("hessian_approximation", "limited-memory");
                enable_hessian = false;
            } else {
                const auto &val = std::get<std::string>(option.second);
                app->Options()->SetStringValue(option.first, val);
                if (option.first == "hessian_approximation" && val != "exact") {
                    enable_hessian = false;
                }
            }
        }
    }

    app->Options()->SetStringValue("linear_solver", "mumps");

    NonlinearProblem problem(&prog, result, initial_guess, enable_hessian);

    // 初始化求解器
    ApplicationReturnStatus status = app->Initialize();
    VERNON_EXPECT(status == Solve_Succeeded, "Ipopt initialization failed!");

    // 求解问题
    status = app->OptimizeTNLP(&problem);

    // 输出结果状态
    if (status == Solve_Succeeded) {
        std::cout << "优化成功！" << std::endl;
    } else {
        std::cout << "优化失败，状态码：" << status << std::endl;
    }
}

} // namespace vernon