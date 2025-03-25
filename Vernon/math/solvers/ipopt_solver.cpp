#include "ipopt_solver.h"
using namespace Ipopt;

namespace vernon {

namespace {

/// Structure to marshall data into the NLopt callback functions,
/// which take only a single pointer argument.
struct WrappedConstraint {
    WrappedConstraint(const Constraint *constraint_in, const VectorXDecisionVariable *vars_in,
                      const MathematicalProgram *prog_in)
        : constraint(constraint_in), vars(vars_in), prog(prog_in), force_bounds(false), force_upper(false) {}

    const Constraint *constraint;
    const VectorXDecisionVariable *vars;
    const MathematicalProgram *prog;
    bool force_bounds; ///< force usage of only upper or lower bounds
    bool force_upper;  ///< Only used if force_bounds is set.  Selects
    ///< which bounds are being tested (lower bound
    ///< vs. upper bound).
    std::set<size_t> active_constraints;
};

class NonlinearProblem : public TNLP {
private:
    const MathematicalProgram *prog_;
    Eigen::MatrixXd jacobian_;
    Eigen::MatrixXd hessian_;
    Eigen::VectorXd x_min_;
    Eigen::VectorXd x_max_;
    Eigen::VectorXd equality_bounds_;
    Eigen::VectorXd inequality_lower_bounds_;
    Eigen::VectorXd inequality_upper_bounds_;

    Option<Eigen::VectorXd> initial_guess_;

    Eigen::VectorXd solution_;
    double objective_value_;

    int var_num_{0};
    std::function<double(const Eigen::VectorXd &)> eval_objective_;
    std::function<Eigen::VectorXd(const Eigen::VectorXd &)> eval_objective_grad_;
    // second param is obj_factor which used to scale hessian
    std::function<Eigen::MatrixXd(const Eigen::VectorXd &, double)> eval_objective_hessian_;

    int equality_num_{0};
    std::function<Eigen::VectorXd(const Eigen::VectorXd &)> eval_equality_;
    std::function<Eigen::MatrixXd(const Eigen::VectorXd &)> eval_equality_grad_;
    // inequlity constraint
    int inequality_num_{0};
    std::function<Eigen::VectorXd(const Eigen::VectorXd &)> eval_inequality_;
    std::function<Eigen::MatrixXd(const Eigen::VectorXd &)> eval_inequality_grad_;

public:
    NonlinearProblem(const MathematicalProgram *prog) : prog_(prog) {
        double constraint_tol = 1e-6;
        std::list<WrappedConstraint> wrapped_vector;
        for (const auto &c : prog_->generic_constraints()) {
            wrapConstraint(c, constraint_tol, &wrapped_vector);
        }

        // for (const auto& c : prog_->quadratic_constraints()) {
        //    WrapConstraint(prog, c, constraint_tol, &opt, &wrapped_vector);
        //}

        // for (const auto& c : prog_->lorentz_cone_constraints()) {
        //    WrapConstraint(prog, c, constraint_tol, &opt, &wrapped_vector);
        //}

        // for (const auto& c : prog_->rotated_lorentz_cone_constraints()) {
        //    WrapConstraint(prog, c, constraint_tol, &opt, &wrapped_vector);
        //}

        for (const auto &c : prog_->linear_equality_constraints()) {
            wrapConstraint(c, constraint_tol, &wrapped_vector);
        }

        for (const auto &c : prog_->linear_constraints()) {
            wrapConstraint(c, constraint_tol, &wrapped_vector);
        }
    }

    // 返回问题规模信息
    bool get_nlp_info(Index &n, Index &m, Index &nnz_jac_g, Index &nnz_h_lag, IndexStyleEnum &index_style) override {
        n = var_num_;                        // 变量数量
        m = equality_num_ + inequality_num_; // 总约束数量

        // 雅可比非零元素数（线性约束的雅可比是常数）
        nnz_jac_g = jacobian_.nonZeros();

        // 海森矩阵非零元素数（二次目标函数的海森是Q）
        nnz_h_lag = hessian_.nonZeros();

        index_style = TNLP::C_STYLE; // C数组索引风格
        return true;
    }

    // 设置变量边界
    bool get_bounds_info(Index n, Number *x_l, Number *x_u, Index m, Number *g_l, Number *g_u) override {
        // 变量边界
        for (int i = 0; i < var_num_; ++i) {
            x_l[i] = x_min_[i];
            x_u[i] = x_max_[i];
        }

        // 约束边界
        Index idx = 0;

        // 等式约束: c(x) = 0
        for (Index i = 0; i < equality_num_; ++i) {
            g_l[idx] = g_u[idx] = equality_bounds_(i);
            ++idx;
        }

        // 不等式约束: g_ineq_l <= g(x) <= g_ineq_u
        for (Index i = 0; i < inequality_num_; ++i) {
            g_l[idx] = inequality_lower_bounds_(i);
            g_u[idx] = inequality_upper_bounds_(i);
            ++idx;
        }
        return true;
    }

    // 设置初始猜测值
    bool get_starting_point(Index n, bool init_x, Number *x, bool init_z, Number *z_L, Number *z_U, Index m,
                            bool init_lambda, Number *lambda) override {
        // 初始猜测设为变量下限和上限的平均值
        if (initial_guess_.has_value()) {
            for (int i = 0; i < var_num_; ++i) {
                x[i] = initial_guess_.value()(i);
            }
        } else {
            for (int i = 0; i < var_num_; ++i) {
                x[i] = 0;
            }
        }
        return true;
    }

    // 计算目标函数值
    bool eval_f(Index n, const Number *x, bool new_x, Number &obj_value) override {
        Eigen::Map<const Eigen::VectorXd> x_vec(x, var_num_);
        obj_value = eval_objective_(x_vec);
        return true;
    }

    // 计算目标函数梯度
    bool eval_grad_f(Index n, const Number *x, bool new_x, Number *grad_f) override {
        Eigen::Map<const Eigen::VectorXd> x_vec(x, var_num_);
        Eigen::Map<Eigen::VectorXd> grad(grad_f, var_num_);
        grad = eval_objective_grad_(x_vec);
        return true;
    }

    // 计算约束函数值
    bool eval_g(Index n, const Number *x, bool new_x, Index m, Number *g) override {
        Eigen::Map<const Eigen::VectorXd> x_vec(x, var_num_);

        // 等式约束：c(x)=0
        Eigen::VectorXd eq_con = eval_equality_(x_vec);
        for (int i = 0; i < equality_num_; ++i) {
            g[i] = eq_con[i];
        }

        // 不等式约束：min<= g(x) <=max
        Eigen::VectorXd ineq_con = eval_inequality_(x_vec);
        for (int i = 0; i < inequality_num_; ++i) {
            g[i + equality_num_] = ineq_con[i];
        }
        return true;
    }

    // 计算雅可比矩阵（线性约束的雅可比是常数）
    bool eval_jac_g(Index n, const Number *x, bool new_x, Index m, Index nele_jac, Index *iRow, Index *jCol,
                    Number *values) override {
        if (values == NULL) { // 仅填充结构
            // 填充雅可比结构
            return true;

        } else { // 填充数值
            // 计算实际雅可比值
            const Eigen::VectorXd x_vec = Eigen::Map<const Eigen::VectorXd>(x, n);
            Eigen::MatrixXd J_eq = eval_equality_grad_(x_vec);
            Eigen::MatrixXd J_ineq = eval_inequality_grad_(x_vec);

            int nnz = 0;
            fill_jac_values(J_eq, 0, nnz, values);
            fill_jac_values(J_ineq, equality_num_, nnz, values);
        }
        return true;
    }

    // 可选：提供海森矩阵结构（对于二次问题可优化）
    bool eval_h(Index n, const Number *x, bool new_x, Number obj_factor, Index m, const Number *lambda, bool new_lambda,
                Index nele_hess, Index *iRow, Index *jCol, Number *values) override {
        if (values == NULL) {
            // 填充海森矩阵结构（Q的非零元素）
            return true;
        } else {
            Eigen::Map<const Eigen::VectorXd> x_vec(x, n);
            // 填充海森数值（Q矩阵乘以obj_factor）
            int nnz = 0;
            Eigen::MatrixXd hessian = eval_objective_hessian_(x_vec, obj_factor);
            for (int j = 0; j < hessian.cols(); ++j) {
                for (int i = 0; i < hessian.rows(); ++i) {
                    if (!(std::abs(hessian(i, j)) < 1e-10)) {
                        values[nnz++] = obj_factor * hessian(i, j);
                    }
                }
            }
        }
        return true;
    }

    // 处理最终解
    void finalize_solution(SolverReturn status, Index n, const Number *x, const Number *z_L, const Number *z_U, Index m,
                           const Number *g, const Number *lambda, Number obj_value, const IpoptData *ip_data,
                           IpoptCalculatedQuantities *ip_cq) override {
        std::cout << "\nSolution:" << std::endl;
        for (int i = 0; i < n; ++i) {
            std::cout << "x[" << i << "] = " << x[i] << std::endl;
            solution_(i) = x[i];
        }
        std::cout << "Objective value: " << obj_value << std::endl;
        objective_value_ = obj_value;
    }

    Eigen::VectorXd get_solution() const { return solution_; }
    double get_obj_value() const { return objective_value_; }

private:
    // 辅助函数：填充雅可比结构
    void fill_jac_structure(const Eigen::MatrixXd &J, int row_offset, int &nnz, Index *iRow, Index *jCol) {
        for (int i = 0; i < J.rows(); ++i) {
            for (int j = 0; j < J.cols(); ++j) {
                if (J(i, j) != 0.0) {
                    iRow[nnz] = row_offset + i;
                    jCol[nnz] = j;
                    ++nnz;
                }
            }
        }
    }

    // 辅助函数：填充雅可比数值
    void fill_jac_values(const Eigen::MatrixXd &J, int row_offset, int &nnz, Number *values) {
        for (int i = 0; i < J.rows(); ++i) {
            for (int j = 0; j < J.cols(); ++j) {
                if (J(i, j) != 0.0) {
                    values[nnz++] = J(i, j);
                }
            }
        }
    }

    template <typename C>
    void wrapConstraint(const Binding<C> &binding, double constraint_tol, std::list<WrappedConstraint> *wrapped_list) {
        // Version of the wrapped constraint which refers only to equality
        // constraints (if any), and will be used with
        // add_equality_mconstraint.
        WrappedConstraint wrapped_eq(binding.evaluator().get(), &binding.variables(), prog_);

        // Version of the wrapped constraint which refers only to inequality
        // constraints (if any), and will be used with
        // add_equality_mconstraint.
        WrappedConstraint wrapped_in(binding.evaluator().get(), &binding.variables(), prog_);

        bool is_pure_inequality = true;
        const Eigen::VectorXd &lower_bound = binding.evaluator()->lower_bound();
        const Eigen::VectorXd &upper_bound = binding.evaluator()->upper_bound();
        for (size_t i = 0; i < static_cast<size_t>(lower_bound.size()); i++) {
            if (lower_bound(i) == upper_bound(i)) {
                wrapped_eq.active_constraints.insert(i);
            } else {
                if ((lower_bound(i) != -std::numeric_limits<double>::infinity()) &&
                    (upper_bound(i) != std::numeric_limits<double>::infinity())) {
                    is_pure_inequality = false;
                }
                wrapped_in.active_constraints.insert(i);
            }
        }

        if (wrapped_eq.active_constraints.size()) {
            wrapped_list->push_back(wrapped_eq);
            std::vector<double> tol(wrapped_eq.active_constraints.size(), constraint_tol);
            assert(tol.size() == wrapped_eq.active_constraints.size());
            assert(&wrapped_list->back() != nullptr);
            // opt->add_equality_mconstraint(EvaluateVectorConstraint, &wrapped_list->back(), tol);
        }

        if (wrapped_in.active_constraints.size()) {
            std::vector<double> tol(wrapped_in.active_constraints.size(), constraint_tol);
            wrapped_list->push_back(wrapped_in);
            if (is_pure_inequality) {
                addInequalityConstraint();
                // opt->add_inequality_mconstraint(EvaluateVectorConstraint, &wrapped_list->back(), tol);
            } else {
                wrapped_list->back().force_bounds = true;
                wrapped_list->back().force_upper = true;
                // opt->add_inequality_mconstraint(EvaluateVectorConstraint, &wrapped_list->back(), tol);

                wrapped_list->push_back(wrapped_in);
                wrapped_list->back().force_bounds = true;
                wrapped_list->back().force_upper = false;
                // opt->add_inequality_mconstraint(EvaluateVectorConstraint, &wrapped_list->back(), tol);
            }
        }
    }
    void addInequalityConstraint() {}
};

} // namespace
IpoptSolver::IpoptSolver() : SolverBase(id(), &is_available) {}
IpoptSolver::~IpoptSolver() {}

/** The key name for the string-valued algorithm. */
std::string IpoptSolver::algorithmName() { return "algorithm"; }

SolverId IpoptSolver::id() {
    static const SolverId singleton("Ipopt");
    return singleton;
}

bool IpoptSolver::is_available() { return true; }

void IpoptSolver::solveImpl(const MathematicalProgram &prog, const Eigen::VectorXd &initial_guess,
                            const SolverOptions *options, MathematicalProgramResult *result) const {
    // 创建Ipopt求解器
    SmartPtr<IpoptApplication> app = IpoptApplicationFactory();

    NonlinearProblem problem(&prog);
    // 设置求解器选项
    app->Options()->SetNumericValue("tol", 1e-7);                     // 收敛容差
    app->Options()->SetIntegerValue("max_iter", 100);                 // 最大迭代次数
    app->Options()->SetStringValue("mu_strategy", "adaptive");        // 障碍参数策略
    app->Options()->SetStringValue("hessian_approximation", "exact"); // 精确海森

    // 初始化求解器
    ApplicationReturnStatus status = app->Initialize();
    VERNON_EXPECT(status == Solve_Succeeded, "Ipopt initialization failed!");

    // 求解问题
    status = app->OptimizeTNLP(&problem);

    // 输出结果状态
    if (status == Solve_Succeeded) {

        std::cout << "优化成功！" << std::endl;
        problem.get_solution();
        problem.get_obj_value();
    } else {
        std::cout << "优化失败，状态码：" << status << std::endl;
    }
}

} // namespace vernon