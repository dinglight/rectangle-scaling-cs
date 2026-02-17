// =============================================================================
// RectGeometry.cs
// 几何辅助工具：计算矩形顶点、垂线段端点，以及对结果进行正确性验证。
// 此文件不含任何优化逻辑，仅用于「直接几何计算」和「验证」。
// =============================================================================

using System;
using System.Collections.Generic;

namespace RectScaling
{
    /// <summary>
    /// 旋转矩形的几何工具类。
    /// </summary>
    public static class RectGeometry
    {
        /// <summary>
        /// 计算旋转矩形的四个顶点世界坐标（顺序：左上、右上、右下、左下）。
        ///
        /// 推导：
        ///   顶点 i 局部坐标 = (sx·w/2, sy·h/2)
        ///   世界坐标 = R(θ) · 局部坐标 + 中心
        ///   其中 R(θ) = [[cosθ, -sinθ], [sinθ, cosθ]]
        /// </summary>
        public static Vec2[] GetVertices(double cx, double cy, double w, double h, double theta)
        {
            double cosT = Math.Cos(theta), sinT = Math.Sin(theta);

            (int sx, int sy)[] signs = [(-1, -1), (1, -1), (1, 1), (-1, 1)];
            var verts = new Vec2[4];
            for (int i = 0; i < 4; i++)
            {
                double lx = signs[i].sx * w / 2;
                double ly = signs[i].sy * h / 2;
                verts[i] = new Vec2(
                    cosT * lx - sinT * ly + cx,
                    sinT * lx + cosT * ly + cy
                );
            }
            return verts;
        }

        /// <summary>
        /// 计算底边中点和垂线段外端点。
        ///
        /// 底边中点局部坐标 = (0, h/2)
        /// 世界坐标 = R(θ)·(0, h/2) + center = (-sinθ·h/2 + cx, cosθ·h/2 + cy)
        ///
        /// 垂线方向（世界坐标）= R(θ)·(0,1) = (-sinθ, cosθ)
        /// 外端点 = 底边中点 + m·(-sinθ, cosθ)
        /// </summary>
        public static (Vec2 BottomCenter, Vec2 PerpTip) GetPerpPoints(
            double cx, double cy, double h, double theta, double m)
        {
            double cosT = Math.Cos(theta), sinT = Math.Sin(theta);

            var bottomCenter = new Vec2(
                cx - sinT * h / 2,
                cy + cosT * h / 2
            );
            var perpTip = new Vec2(
                bottomCenter.X + m * (-sinT),
                bottomCenter.Y + m * cosT
            );
            return (bottomCenter, perpTip);
        }

        /// <summary>判断点是否在大矩形边界内（含边界）</summary>
        public static bool IsInsideBounds(Vec2 pt, Bounds b)
            => pt.X >= b.XMin - 1e-8 && pt.X <= b.XMax + 1e-8
            && pt.Y >= b.YMin - 1e-8 && pt.Y <= b.YMax + 1e-8;
    }

    /// <summary>
    /// 对求解结果进行独立几何验证（用于测试，不参与求解逻辑）。
    /// </summary>
    public static class ResultValidator
    {
        public record ViolationInfo(string Point, Vec2 Coord, string Axis, double Value, double Limit);

        /// <summary>
        /// 验证给定求解结果的所有约束点是否都在大矩形内。
        /// 返回所有越界信息（为空则验证通过）。
        /// </summary>
        public static IReadOnlyList<ViolationInfo> Validate(
            SmallRect rect, double m, Bounds bounds, ScalingResult result)
        {
            var violations = new List<ViolationInfo>();

            // 获取缩放后的顶点
            var verts = RectGeometry.GetVertices(
                result.NewCenter.X, result.NewCenter.Y,
                result.NewW, result.NewH, rect.Theta);

            string[] labels = ["V0", "V1", "V2", "V3"];
            for (int i = 0; i < 4; i++)
                CheckPoint(verts[i], labels[i], bounds, violations);

            // 垂线外端点
            var (_, tip) = RectGeometry.GetPerpPoints(
                result.NewCenter.X, result.NewCenter.Y,
                result.NewH, rect.Theta, m);
            CheckPoint(tip, "Perp", bounds, violations);

            return violations;
        }

        private static void CheckPoint(Vec2 pt, string label, Bounds b, List<ViolationInfo> list)
        {
            if (pt.X < b.XMin - 1e-6) list.Add(new(label, pt, "x", pt.X, b.XMin));
            if (pt.X > b.XMax + 1e-6) list.Add(new(label, pt, "x", pt.X, b.XMax));
            if (pt.Y < b.YMin - 1e-6) list.Add(new(label, pt, "y", pt.Y, b.YMin));
            if (pt.Y > b.YMax + 1e-6) list.Add(new(label, pt, "y", pt.Y, b.YMax));
        }
    }
}
