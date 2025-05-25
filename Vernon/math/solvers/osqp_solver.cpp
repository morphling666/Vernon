#include "osqp_solver.h"
#include "osqp.h"

namespace vernon {

OSQPSolverInternal::OSQPSolverInternal(Eigen::MatrixXd Q, Eigen::MatrixXd q, Option<Constraint> constraint)
    : Q_(std::move(Q)), q_(std::move(q)), constraint_(std::move(constraint)) {}

void OSQPSolverInternal::setQuatraticCost(Eigen::MatrixXd Q, Eigen::MatrixXd q) {
    Q_ = std::move(Q);
    q_ = std::move(q);
}

void OSQPSolverInternal::setConstraint(Constraint constraint) { constraint_ = std::move(constraint); }

OSQPSolverInternal::Result OSQPSolverInternal::solve() {
    // 变量维度
    int n = Q_.rows();                                           // 变量数
    int m = constraint_.has_value() ? constraint_->C.rows() : n; // 约束数

    // 目标函数矩阵 P (半正定)
    Eigen::SparseMatrix<double> P_sparse = Q_.triangularView<Eigen::Upper>().toDenseMatrix().sparseView();
    P_sparse.makeCompressed(); // 压缩存储格式
    // Eigen::SparseMatrix<double> P_sparse(Q_.rows(), Q_.cols());
    // P_sparse.reserve(Q_.triangularView<Eigen::Upper>().nonZeros()); // 预分配内存

    // // 遍历上三角部分并填充稀疏矩阵
    // for (int col = 0; col < Q_.cols(); ++col) {
    //     for (int row = 0; row <= col; ++row) {
    //         double val = Q_(row, col);
    //         if (val != 0) {
    //             P_sparse.insert(row, col) = val;
    //         }
    //     }
    // }
    // P_sparse.makeCompressed();

    // 构造约束矩阵A = C的稀疏形式
    Eigen::MatrixXd C;
    Eigen::VectorXd lb;
    Eigen::VectorXd ub;

    if (constraint_.has_value()) {
        C = constraint_->C;
        lb = constraint_->lb;
        ub = constraint_->ub;
        for (int i = 0; i < lb.size(); ++i) {
            if (lb(i) == -std::numeric_limits<double>::infinity()) {
                lb(i) = -OSQP_INFTY;
            }
        }
        for (int i = 0; i < ub.size(); ++i) {
            if (ub(i) == std::numeric_limits<double>::infinity()) {
                ub(i) = OSQP_INFTY;
            }
        }
        // utils::println("lb=\n{}", lb);
        // utils::println("ub=\n{}", ub);
    } else {
        C = Eigen::MatrixXd::Identity(n, n);
        lb = Eigen::VectorXd::Constant(n, -OSQP_INFTY);
        ub = Eigen::VectorXd::Constant(n, OSQP_INFTY);
    }

    Eigen::SparseMatrix<double> A_sparse = C.sparseView();
    A_sparse.makeCompressed();

    // ============================== 转换为 OSQP 输入格式 ==============================
    // 将 Eigen 稀疏矩阵转换为 OSQP 的 CSC 格式
    // 注意: OSQP 需要完整的 P 和 A 矩阵（包括上三角和下三角）
    // 这里假设 P 已经是对称的，只存储上三角部分
    // ============================== 手动转换索引类型 ==============================
    // 将 Eigen 的 int 索引数组转换为 c_int (long long) 数组
    std::vector<OSQPInt> P_outer_indices(P_sparse.outerIndexPtr(), P_sparse.outerIndexPtr() + P_sparse.outerSize() + 1);
    std::vector<OSQPInt> P_inner_indices(P_sparse.innerIndexPtr(), P_sparse.innerIndexPtr() + P_sparse.nonZeros());

    std::vector<OSQPInt> A_outer_indices(A_sparse.outerIndexPtr(), A_sparse.outerIndexPtr() + A_sparse.outerSize() + 1);
    std::vector<OSQPInt> A_inner_indices(A_sparse.innerIndexPtr(), A_sparse.innerIndexPtr() + A_sparse.nonZeros());

    // 转换 P 矩阵为 CSC 格式
    OSQPCscMatrix P_csc;
    P_csc.nzmax = P_sparse.nonZeros();
    P_csc.m = n;
    P_csc.n = n;
    P_csc.p = P_outer_indices.data();
    P_csc.i = P_inner_indices.data();
    P_csc.x = P_sparse.valuePtr();
    P_csc.nz = -1; // 表示 CSC 格式

    // 转换 A 矩阵为 CSC 格式
    OSQPCscMatrix A_csc;
    A_csc.nzmax = A_sparse.nonZeros();
    A_csc.m = m;
    A_csc.n = n;
    A_csc.p = A_outer_indices.data();
    A_csc.i = A_inner_indices.data();
    A_csc.x = A_sparse.valuePtr();
    A_csc.nz = -1;

    // ============================== 配置 OSQP 求解器 ==============================
    OSQPSolver *solver;
    OSQPSettings settings;

    // 设置参数（使用默认参数）
    osqp_set_default_settings(&settings);
    settings.verbose = 1; // 打印求解过程
    // 创建求解器
    osqp_setup(&solver, &P_csc, q_.data(), &A_csc, lb.data(), ub.data(), m, n, &settings);

    // ============================== 求解问题 ==============================
    osqp_solve(solver);

    OSQPSolverInternal::Result result;
    // ============================== 输出结果 ==============================
    if (solver->info->status_val == OSQP_SOLVED) {
        result.x = Eigen::Map<Eigen::VectorXd>(solver->solution->x, n);
        std::cout << "optimal x:" << result.x.transpose() << std::endl;
        std::cout << "optimal objective: " << solver->info->obj_val << std::endl;
    } else {
        std::cout << "solve faile! error code: " << solver->info->status_val << std::endl;
    }

    // ============================== 清理内存 ==============================
    osqp_cleanup(solver);

    return result;
}

} // namespace vernon