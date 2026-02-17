// =============================================================================
// RectScaling.cs
// 旋转矩形缩放问题 — 精确几何数学解法
//
// ┌──────────────────────────────────────────────────────────────────────────┐
// │  核心定理                                                                 │
// │                                                                           │
// │  无论双向缩放还是单向缩放，固定锚点 A 后，所有受约束点的坐标均是            │
// │  缩放因子 k 的线性函数：                                                   │
// │                                                                           │
// │    P_x(k) = a_x · k + b_x                                                │
// │    P_y(k) = a_y · k + b_y                                                │
// │                                                                           │
// │  因此边界约束 x_min ≤ P_x(k) ≤ x_max 等价于 k 的线性不等式，              │
// │  最终：k_max = min{ 所有约束上界 }                                         │
// └──────────────────────────────────────────────────────────────────────────┘
//
// ┌──────────────────────────────────────────────────────────────────────────┐
// │  坐标推导                                                                 │
// │                                                                           │
// │  设锚点 A，原始中心 C₀，旋转角 θ                                           │
// │  令 δ = C₀ − A（中心相对锚点的位移）                                       │
// │                                                                           │
// │  中心运动（所有模式通用）：                                                 │
// │    C(k) = A + k · δ                                                       │
// │                                                                           │
// │  顶点 i 的局部坐标（以中心为原点）：                                         │
// │    local = (sx · W(k)/2,  sy · H(k)/2)，其中 sx, sy ∈ {±1}              │
// │                                                                           │
// │  各模式的缩放维度：                                                         │
// │    双向：W(k) = w·k，H(k) = h·k                                           │
// │    缩宽：W(k) = w·k，H(k) = h                                             │
// │    缩高：W(k) = w，  H(k) = h·k                                           │
// │                                                                           │
// │  顶点世界坐标展开（整理为 a·k + b 形式）：                                  │
// │    V_x(k) = cosθ·sx·W(k)/2 − sinθ·sy·H(k)/2 + C_x(k)                   │
// │           = k·[cosθ·sx·(scW?w/2:0) − sinθ·sy·(scH?h/2:0) + δ_x]        │
// │             + [cosθ·sx·(scW?0:w/2) − sinθ·sy·(scH?0:h/2) + A_x]        │
// │                                                                           │
// │  垂线端点：底边中点(局部) = (0, H(k)/2)，垂线方向 = R(θ)·(0,1)            │
// │           方向分量 m·(−sinθ, cosθ) 为常数，只进入常数项 b                   │
// └──────────────────────────────────────────────────────────────────────────┘
//
// 代码分层：
//   层 1  LinearMath      — 纯代数，与几何无关
//   层 2  GeometryLinear  — 将矩形点坐标线性化
//   层 3  Anchors         — 锚点几何计算
//   层 4  Solver          — 对外求解接口
// =============================================================================

using System;
using System.Collections.Generic;
using System.Linq;

namespace RectScaling
{
    // =========================================================================
    // 基础数据结构
    // =========================================================================

    /// <summary>二维向量（屏幕坐标系）</summary>
    public readonly record struct Vec2(double X, double Y)
    {
        public static Vec2 operator +(Vec2 a, Vec2 b) => new(a.X + b.X, a.Y + b.Y);
        public static Vec2 operator -(Vec2 a, Vec2 b) => new(a.X - b.X, a.Y - b.Y);
        public static Vec2 operator *(double s, Vec2 v) => new(s * v.X, s * v.Y);
        public override string ToString() => $"({X:F3}, {Y:F3})";
    }

    /// <summary>
    /// 大矩形边界（屏幕坐标系，y 轴向下）
    /// </summary>
    public readonly record struct Bounds(double XMin, double XMax, double YMin, double YMax);

    /// <summary>
    /// 小矩形初始参数
    /// </summary>
    public readonly record struct SmallRect(
        double Cx,      // 中心 x
        double Cy,      // 中心 y
        double W,       // 宽度
        double H,       // 高度
        double Theta    // 旋转角（弧度），正方向与 Math.Cos/Sin 一致
    )
    {
        public Vec2 Center => new(Cx, Cy);
    }

    /// <summary>
    /// 一个受约束点坐标关于缩放因子 k 的线性表达：
    ///   x(k) = Ax·k + Bx
    ///   y(k) = Ay·k + By
    /// </summary>
    internal readonly record struct LinearPoint(
        double Ax, double Bx,
        double Ay, double By,
        string Label
    )
    {
        /// <summary>代入具体 k 值，求世界坐标</summary>
        public Vec2 Evaluate(double k) => new(Ax * k + Bx, Ay * k + By);
    }

    /// <summary>求解结果</summary>
    public sealed class ScalingResult
    {
        /// <summary>最大缩放因子</summary>
        public double KMax { get; init; }
        /// <summary>缩放后宽度</summary>
        public double NewW { get; init; }
        /// <summary>缩放后高度</summary>
        public double NewH { get; init; }
        /// <summary>缩放后中心坐标</summary>
        public Vec2 NewCenter { get; init; }
        /// <summary>锚点坐标（固定不动）</summary>
        public Vec2 Anchor { get; init; }
        /// <summary>决定 k_max 的紧约束名称</summary>
        public IReadOnlyList<string> BindingConstraints { get; init; } = [];
        /// <summary>方案描述</summary>
        public string Label { get; init; } = "";

        public override string ToString() =>
            $"k={KMax:F6}  尺寸={NewW:F2}×{NewH:F2}  中心={NewCenter}  [{Label}]  紧约束=[{string.Join(", ", BindingConstraints)}]";
    }

    // =========================================================================
    // 层 1：纯代数 — 线性约束求解
    // =========================================================================

    /// <summary>
    /// 将坐标约束转换为 k 的上下界，以及从多个约束中找出最大可行 k。
    /// 此层与几何完全无关。
    /// </summary>
    internal static class LinearMath
    {
        private const double Eps = 1e-10;

        /// <summary>
        /// 给定 P(k) = a·k + b 和边界 [lo, hi]，返回 k 的合法范围 [kLo, kHi]。
        ///
        /// 推导：
        ///   lo ≤ a·k + b ≤ hi
        ///   → (lo - b)/a ≤ k ≤ (hi - b)/a   （a > 0）
        ///   → (hi - b)/a ≤ k ≤ (lo - b)/a   （a &lt; 0，不等号翻转）
        ///   → 若 a ≈ 0：点不移动，b 在 [lo,hi] 内则无约束，否则不可行
        /// </summary>
        public static (double Lo, double Hi) KRange(double a, double b, double lo, double hi)
        {
            if (Math.Abs(a) < Eps)
            {
                // 点不随 k 移动
                bool inBounds = b >= lo - Eps && b <= hi + Eps;
                return inBounds ? (double.NegativeInfinity, double.PositiveInfinity)
                                : (double.PositiveInfinity, double.NegativeInfinity); // 不可行
            }
            double k1 = (lo - b) / a;
            double k2 = (hi - b) / a;
            return a > 0 ? (k1, k2) : (k2, k1); // 保证 Lo ≤ Hi
        }

        /// <summary>
        /// 从所有受约束点中求最大可行 k_max = min{ 所有约束上界 }。
        /// 同时记录达到上界的"紧约束"名称列表。
        /// </summary>
        public static (double KMax, List<string> Binding) SolveMaxK(
            IEnumerable<LinearPoint> points, Bounds bounds)
        {
            double kMax = double.PositiveInfinity;
            var binding = new List<string>();

            foreach (var pt in points)
            {
                // x 和 y 分别产生一个 [kLo, kHi] 约束
                var (_, kxHi) = KRange(pt.Ax, pt.Bx, bounds.XMin, bounds.XMax);
                var (_, kyHi) = KRange(pt.Ay, pt.By, bounds.YMin, bounds.YMax);

                foreach (var (kHi, dim) in new[] { (kxHi, "x"), (kyHi, "y") })
                {
                    if (kHi < kMax - 1e-9)
                    {
                        kMax = kHi;
                        binding = [$"{pt.Label}.{dim}"];   // 更紧的上界，重置
                    }
                    else if (Math.Abs(kHi - kMax) < 1e-8)
                    {
                        binding.Add($"{pt.Label}.{dim}");  // 同等紧，追加
                    }
                }
            }
            return (kMax, binding);
        }
    }

    // =========================================================================
    // 层 2：几何线性化 — 将矩形各点坐标表示为 a·k + b
    // =========================================================================

    /// <summary>
    /// 根据缩放模式（scaleW / scaleH）和锚点，构建所有受约束点的线性系数。
    /// </summary>
    internal static class GeometryLinear
    {
        // 四个顶点的局部符号：(sx, sy)，各为 ±1
        // 顺序：左上、右上、右下、左下
        private static readonly (int Sx, int Sy, string Label)[] VertexDefs =
        [
            (-1, -1, "V0"), (1, -1, "V1"), (1, 1, "V2"), (-1, 1, "V3")
        ];

        /// <summary>
        /// 计算顶点 (sx, sy) 的线性系数 { Ax, Bx, Ay, By }。
        ///
        /// 推导（见文件头注释）：
        ///   设 δ = C₀ − A（中心相对锚点位移）
        ///
        ///   局部坐标中「含 k」的半轴：
        ///     lwK = scaleW ? sx·w/2 : 0
        ///     lhK = scaleH ? sy·h/2 : 0
        ///   局部坐标中「固定」的半轴：
        ///     lwC = scaleW ? 0 : sx·w/2
        ///     lhC = scaleH ? 0 : sy·h/2
        ///
        ///   旋转后 k 系数：cosθ·lwK − sinθ·lhK + δ_x（x 方向）
        ///   旋转后常数项：cosθ·lwC − sinθ·lhC + A_x
        /// </summary>
        private static LinearPoint VertexCoeffs(
            double cosT, double sinT,
            int sx, int sy,
            double w, double h,
            bool scaleW, bool scaleH,
            Vec2 anchor, Vec2 delta,
            string label)
        {
            // 局部坐标：随 k 变化的半轴（对应缩放维度）
            double lwK = scaleW ? sx * w / 2 : 0;
            double lhK = scaleH ? sy * h / 2 : 0;
            // 局部坐标：固定的半轴（对应不缩放维度）
            double lwC = scaleW ? 0 : sx * w / 2;
            double lhC = scaleH ? 0 : sy * h / 2;

            return new LinearPoint(
                Ax: cosT * lwK - sinT * lhK + delta.X, // x 方向 k 系数
                Bx: cosT * lwC - sinT * lhC + anchor.X, // x 方向常数
                Ay: sinT * lwK + cosT * lhK + delta.Y, // y 方向 k 系数
                By: sinT * lwC + cosT * lhC + anchor.Y, // y 方向常数
                Label: label
            );
        }

        /// <summary>
        /// 计算垂线段外端点的线性系数。
        ///
        /// 推导：
        ///   底边中点局部坐标 = (0, H(k)/2)，其中 H(k)/2 的 k 系数 = scaleH ? h/2 : 0
        ///
        ///   底边中点世界坐标：
        ///     x(k) = −sinθ·(H(k)/2) + C_x(k)
        ///     y(k) = +cosθ·(H(k)/2) + C_y(k)
        ///
        ///   垂线方向（世界坐标）= R(θ)·(0,1) = (−sinθ, cosθ)，为常数
        ///   外端点 = 底边中点 + m·(−sinθ, cosθ)
        ///   → m 项只加到常数 b，不影响 k 系数 a
        /// </summary>
        private static LinearPoint PerpCoeffs(
            double cosT, double sinT,
            double h, bool scaleH,
            Vec2 anchor, Vec2 delta,
            double m)
        {
            // H(k)/2 关于 k 的系数
            double lhK = scaleH ? h / 2 : 0;   // 含 k 的部分
            double lhC = scaleH ? 0 : h / 2;   // 固定部分

            return new LinearPoint(
                Ax: -sinT * lhK + delta.X,
                Bx: -sinT * lhC + anchor.X + m * (-sinT), // m 项进入常数
                Ay:  cosT * lhK + delta.Y,
                By:  cosT * lhC + anchor.Y + m * cosT,
                Label: "Perp"
            );
        }

        /// <summary>
        /// 组合所有受约束点（4 顶点 + 垂线端点）的线性系数列表。
        /// </summary>
        public static IEnumerable<LinearPoint> BuildPoints(
            SmallRect rect, double m,
            Vec2 anchor,
            bool scaleW, bool scaleH)
        {
            double cosT = Math.Cos(rect.Theta);
            double sinT = Math.Sin(rect.Theta);
            Vec2 delta = rect.Center - anchor; // δ = C₀ − A

            // 四个顶点
            foreach (var (sx, sy, label) in VertexDefs)
            {
                yield return VertexCoeffs(cosT, sinT,
                    sx, sy, rect.W, rect.H,
                    scaleW, scaleH,
                    anchor, delta, label);
            }

            // 垂线段外端点
            yield return PerpCoeffs(cosT, sinT, rect.H, scaleH, anchor, delta, m);
        }
    }

    // =========================================================================
    // 层 3：锚点计算
    // =========================================================================

    /// <summary>
    /// 将几何描述（"固定哪个顶点/哪条边"）转换为世界坐标系中的锚点。
    /// </summary>
    internal static class Anchors
    {
        /// <summary>
        /// R(θ) · (lx, ly) — 将局部偏移旋转到世界坐标
        /// </summary>
        private static Vec2 Rotate(double cosT, double sinT, double lx, double ly)
            => new(cosT * lx - sinT * ly, sinT * lx + cosT * ly);

        /// <summary>
        /// 获取锚点的世界坐标。
        ///
        /// 顶点锚（双向缩放）的局部坐标：
        ///   V0(-w/2, -h/2)  V1(w/2, -h/2)  V2(w/2, h/2)  V3(-w/2, h/2)
        ///
        /// 边中点锚（单向缩放）的局部坐标：
        ///   left(-w/2, 0)  right(w/2, 0)  bottom(0, h/2)  top(0, -h/2)
        /// </summary>
        public static Vec2 Get(SmallRect rect, AnchorKey key)
        {
            double cosT = Math.Cos(rect.Theta);
            double sinT = Math.Sin(rect.Theta);
            double w = rect.W, h = rect.H;

            // 局部坐标（以矩形中心为原点）
            (double lx, double ly) = key switch
            {
                AnchorKey.V0     => (-w / 2, -h / 2),
                AnchorKey.V1     => ( w / 2, -h / 2),
                AnchorKey.V2     => ( w / 2,  h / 2),
                AnchorKey.V3     => (-w / 2,  h / 2),
                AnchorKey.Left   => (-w / 2,  0    ),
                AnchorKey.Right  => ( w / 2,  0    ),
                AnchorKey.Bottom => ( 0,       h / 2),
                AnchorKey.Top    => ( 0,      -h / 2),
                _ => throw new ArgumentOutOfRangeException(nameof(key))
            };

            Vec2 offset = Rotate(cosT, sinT, lx, ly);
            return rect.Center + offset;
        }
    }

    /// <summary>锚点类型</summary>
    public enum AnchorKey
    {
        V0, V1, V2, V3,          // 四个顶点（用于双向缩放）
        Left, Right, Bottom, Top  // 四条边中点（用于单向缩放）
    }

    // =========================================================================
    // 层 4：对外求解接口
    // =========================================================================

    /// <summary>
    /// 单向缩放的四种配置。
    /// 每种配置包含（锚点类型、是否缩宽、是否缩高、显示名称）。
    ///
    /// 对称性说明：
    ///   Left / Right 对称（左右镜像），k_max 往往相同，但新中心方向相反。
    ///   Bottom / Top 因垂线段位于底边，方向不同，k_max 通常略有差异。
    /// </summary>
    public static class UniCases
    {
        public record Case(AnchorKey Anchor, bool ScaleW, bool ScaleH, string Label);

        public static readonly IReadOnlyDictionary<string, Case> All =
            new Dictionary<string, Case>
            {
                ["WL"] = new(AnchorKey.Left,   ScaleW: true,  ScaleH: false, "宽度—固定左边"),
                ["WR"] = new(AnchorKey.Right,  ScaleW: true,  ScaleH: false, "宽度—固定右边"),
                ["HB"] = new(AnchorKey.Bottom, ScaleW: false, ScaleH: true,  "高度—固定下边"),
                ["HT"] = new(AnchorKey.Top,    ScaleW: false, ScaleH: true,  "高度—固定上边"),
            };
    }

    /// <summary>
    /// 主求解器。提供双向缩放和单向缩放两种求解方法。
    /// </summary>
    public static class Solver
    {
        /// <summary>
        /// 构建求解结果对象。
        ///
        /// 新中心由"从锚点出发，沿原始方向拉伸 k 倍"确定：
        ///   C_new = A + k · (C₀ − A)
        /// </summary>
        private static ScalingResult? BuildResult(
            SmallRect rect, double m,
            Vec2 anchor, Bounds bounds,
            bool scaleW, bool scaleH,
            string label)
        {
            var points = GeometryLinear.BuildPoints(rect, m, anchor, scaleW, scaleH);
            var (kMax, binding) = LinearMath.SolveMaxK(points, bounds);

            if (!double.IsFinite(kMax) || kMax <= 0) return null;

            // 新中心 = A + k · δ，其中 δ = C₀ − A
            Vec2 newCenter = anchor + kMax * (rect.Center - anchor);

            return new ScalingResult
            {
                KMax    = kMax,
                NewW    = scaleW ? rect.W * kMax : rect.W,
                NewH    = scaleH ? rect.H * kMax : rect.H,
                NewCenter = newCenter,
                Anchor  = anchor,
                BindingConstraints = binding,
                Label   = label,
            };
        }

        /// <summary>
        /// 双向缩放（等比例）：固定某顶点，宽高同比缩放 k 倍。
        ///
        /// <paramref name="vertexIndex"/>: 0=左上, 1=右上, 2=右下, 3=左下
        /// </summary>
        public static ScalingResult? SolveBidirectional(
            SmallRect rect, double m, Bounds bounds, int vertexIndex)
        {
            if (vertexIndex is < 0 or > 3)
                throw new ArgumentOutOfRangeException(nameof(vertexIndex), "顶点索引须在 0-3 之间");

            var anchorKey = (AnchorKey)vertexIndex; // V0..V3 与 0..3 对应
            Vec2 anchor   = Anchors.Get(rect, anchorKey);
            string label  = $"双向 — 固定V{vertexIndex}";

            // 双向缩放：宽高均随 k 变化
            return BuildResult(rect, m, anchor, bounds, scaleW: true, scaleH: true, label);
        }

        /// <summary>
        /// 单向缩放：固定某边中点，只放大宽度或高度。
        ///
        /// <paramref name="caseId"/>: "WL" | "WR" | "HB" | "HT"
        /// </summary>
        public static ScalingResult? SolveUnidirectional(
            SmallRect rect, double m, Bounds bounds, string caseId)
        {
            if (!UniCases.All.TryGetValue(caseId, out var cfg))
                throw new ArgumentException($"无效的 caseId：{caseId}。有效值：{string.Join(", ", UniCases.All.Keys)}", nameof(caseId));

            Vec2 anchor = Anchors.Get(rect, cfg.Anchor);
            return BuildResult(rect, m, anchor, bounds, cfg.ScaleW, cfg.ScaleH, cfg.Label);
        }

        /// <summary>
        /// 求解全部四种单向缩放，返回所有结果和最优解。
        /// 最优解 = k_max 最大的那种方案。
        /// </summary>
        public static (ScalingResult Best, IReadOnlyList<ScalingResult> All)?
            SolveAllUnidirectional(SmallRect rect, double m, Bounds bounds)
        {
            var results = UniCases.All.Keys
                .Select(id => SolveUnidirectional(rect, m, bounds, id))
                .Where(r => r is not null)
                .Select(r => r!)
                .ToList();

            if (results.Count == 0) return null;

            var best = results.MaxBy(r => r.KMax)!;
            return (best, results);
        }
    }
}
