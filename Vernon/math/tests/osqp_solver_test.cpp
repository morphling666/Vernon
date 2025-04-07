#include "osqp.h"
#include <Eigen/Eigen>
#include <gtest/gtest.h>

TEST(OSQPTest, Example) {
    // ============================== 定义优化问题 ==============================
    // 目标函数: min (1/2)x^T P x + q^T x
    // 约束:     A x = b (等式约束)
    //           C x <= d (不等式约束)

    // 变量维度
    const int n = 2;             // x ∈ R^2
    const int m_eq = 1;          // 等式约束数量
    const int m_ineq = 1;        // 不等式约束数量
    const int m = m_eq + m_ineq; // 总约束数量

    // 目标函数矩阵 P (半正定)
    Eigen::SparseMatrix<OSQPFloat> P(n, n);
    P.insert(0, 0) = 1.0; // x1^2
    P.insert(1, 1) = 1.0; // x2^2
    P.makeCompressed();

    // 目标函数向量 q
    Eigen::VectorXd q(n);
    q << 0.0, 0.0;

    // 约束矩阵 A (等式) 和 C (不等式), 合并为完整的约束矩阵 A_full = [A; C]
    Eigen::SparseMatrix<OSQPFloat> A_full(m, n);
    // 等式约束: x1 + x2 = 1.0
    A_full.insert(0, 0) = 1.0;
    A_full.insert(0, 1) = 1.0;
    // 不等式约束: x1 >= 0.0 → -x1 <= 0 → 转换为 C x <= d 形式
    A_full.insert(1, 0) = -1.0; // 对应 -x1 <= 0
    A_full.makeCompressed();

    // 约束上下界 l <= A_full x <= u
    Eigen::VectorXd l(m);
    Eigen::VectorXd u(m);
    // 等式约束: l = u = 1.0
    l << 1.0, -OSQP_INFTY; // 等式约束下界为1.0，不等式约束下界为-∞（无限制）
    u << 1.0, 0.0;         // 等式约束上界为1.0，不等式约束上界为0.0

    // ============================== 转换为 OSQP 输入格式 ==============================
    // 将 Eigen 稀疏矩阵转换为 OSQP 的 CSC 格式
    // 注意: OSQP 需要完整的 P 和 A 矩阵（包括上三角和下三角）
    // 这里假设 P 已经是对称的，只存储上三角部分
    // ============================== 手动转换索引类型 ==============================
    // 将 Eigen 的 int 索引数组转换为 c_int (long long) 数组
    std::vector<OSQPInt> P_outer_indices(P.outerIndexPtr(), P.outerIndexPtr() + P.outerSize() + 1);
    std::vector<OSQPInt> P_inner_indices(P.innerIndexPtr(), P.innerIndexPtr() + P.nonZeros());

    std::vector<OSQPInt> A_outer_indices(A_full.outerIndexPtr(), A_full.outerIndexPtr() + A_full.outerSize() + 1);
    std::vector<OSQPInt> A_inner_indices(A_full.innerIndexPtr(), A_full.innerIndexPtr() + A_full.nonZeros());

    // 转换 P 矩阵为 CSC 格式
    OSQPCscMatrix P_csc;
    P_csc.nzmax = P.nonZeros();
    P_csc.m = n;
    P_csc.n = n;
    P_csc.p = P_outer_indices.data();
    P_csc.i = P_inner_indices.data();
    P_csc.x = P.valuePtr();
    P_csc.nz = -1; // 表示 CSC 格式

    // 转换 A 矩阵为 CSC 格式
    OSQPCscMatrix A_csc;
    A_csc.nzmax = A_full.nonZeros();
    A_csc.m = m;
    A_csc.n = n;
    A_csc.p = A_outer_indices.data();
    A_csc.i = A_inner_indices.data();
    A_csc.x = A_full.valuePtr();
    A_csc.nz = -1;

    // ============================== 配置 OSQP 求解器 ==============================
    OSQPSolver *solver;
    OSQPSettings settings;

    // 设置参数（使用默认参数）
    osqp_set_default_settings(&settings);
    settings.verbose = 1; // 打印求解过程
    // 创建求解器
    osqp_setup(&solver, &P_csc, q.data(), &A_csc, l.data(), u.data(), m, n, &settings);

    // ============================== 求解问题 ==============================
    osqp_solve(solver);

    // ============================== 输出结果 ==============================
    EXPECT_EQ(solver->info->status_val, OSQP_SOLVED);
    if (solver->info->status_val == OSQP_SOLVED) {
        Eigen::Vector2d result(solver->solution->x[0], solver->solution->x[1]);
        std::cout << "optimal x:" << result.transpose() << std::endl;
        std::cout << "optimal objective: " << solver->info->obj_val << std::endl;
        EXPECT_LT((result - Eigen::Vector2d(0.499952, 0.499801)).norm(), 1e-6);
        EXPECT_LT(std::abs(solver->info->obj_val - 0.249877), 1e-6);
    } else {
        std::cout << "solve faile! error code: " << solver->info->status_val << std::endl;
    }

    // ============================== 清理内存 ==============================
    osqp_cleanup(solver);
}
