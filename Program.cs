// =============================================================================
// Program.cs
// 演示程序：展示双向缩放和单向缩放的求解过程与结果
// =============================================================================

using System;
using System.Collections.Generic;
using RectScaling;

// ─── 参数定义 ──────────────────────────────────────────────────────────────
var bounds = new Bounds(XMin: 0, XMax: 800, YMin: 0, YMax: 600);
var rect   = new SmallRect(Cx: 400, Cy: 300, W: 100, H: 60, Theta: Math.PI / 6); // 旋转 30°
double m   = 30; // 垂线段长度

Console.OutputEncoding = System.Text.Encoding.UTF8;

PrintHeader("矩形缩放问题求解器 — C# 精确几何解法");

Console.WriteLine($"  大矩形边界 : [{bounds.XMin}, {bounds.XMax}] × [{bounds.YMin}, {bounds.YMax}]");
Console.WriteLine($"  小矩形中心 : ({rect.Cx}, {rect.Cy})");
Console.WriteLine($"  小矩形尺寸 : {rect.W} × {rect.H}");
Console.WriteLine($"  旋转角     : {rect.Theta * 180 / Math.PI:F1}°  ({rect.Theta:F4} rad)");
Console.WriteLine($"  垂线段长度 : {m}");

// ─── 问题一：双向缩放 ────────────────────────────────────────────────────────
PrintSection("问题一：双向缩放（固定顶点，等比例放大宽高）");

string[] vertexNames = ["左上(V0)", "右上(V1)", "右下(V2)", "左下(V3)"];

for (int vi = 0; vi < 4; vi++)
{
    var result = Solver.SolveBidirectional(rect, m, bounds, vi);
    if (result is null) { Console.WriteLine($"  V{vi}: 无可行解"); continue; }

    Console.WriteLine($"\n  固定 {vertexNames[vi]}");
    PrintResult(result, rect, m, bounds);
}

// ─── 问题二：单向缩放 ────────────────────────────────────────────────────────
PrintSection("问题二：单向缩放（固定边中点，只放大宽或高）");

Console.WriteLine("  逐一求解四种情况：\n");
foreach (var (id, cfg) in UniCases.All)
{
    var result = Solver.SolveUnidirectional(rect, m, bounds, id);
    Console.Write($"  [{id}] {cfg.Label,-14}");
    if (result is null) { Console.WriteLine("  → 无可行解"); continue; }
    Console.WriteLine($"  k={result.KMax:F6}  尺寸={result.NewW:F2}×{result.NewH:F2}" +
                      $"  中心={result.NewCenter}  紧约束=[{string.Join(",", result.BindingConstraints)}]");
}

Console.WriteLine();
Console.WriteLine("  ── 自动最优 ──");
var best = Solver.SolveAllUnidirectional(rect, m, bounds);
if (best is null)
{
    Console.WriteLine("  无可行解");
}
else
{
    var (bestResult, allResults) = best.Value;
    Console.WriteLine($"\n  ★ 最优方案：{bestResult.Label}");
    PrintResult(bestResult, rect, m, bounds);

    Console.WriteLine("\n  所有方案排名：");
    int rank = 1;
    foreach (var r in allResults.OrderByDescending(r => r.KMax))
        Console.WriteLine($"    {rank++}. {r.Label,-14}  k = {r.KMax:F6}  新尺寸 = {r.NewW:F2} × {r.NewH:F2}");
}

// ─── 边界情况测试 ──────────────────────────────────────────────────────────
PrintSection("边界情况测试");
RunEdgeCaseTests(bounds, m);

// ─── 辅助打印函数 ──────────────────────────────────────────────────────────

static void PrintHeader(string title)
{
    string line = new('═', title.Length + 4);
    Console.WriteLine();
    Console.WriteLine($"  {line}");
    Console.WriteLine($"  ║ {title} ║");
    Console.WriteLine($"  {line}");
    Console.WriteLine();
}

static void PrintSection(string title)
{
    Console.WriteLine();
    Console.WriteLine($"  ┌─ {title}");
    Console.WriteLine($"  │");
}

static void PrintResult(ScalingResult r, SmallRect rect, double m, Bounds bounds)
{
    Console.WriteLine($"    最大缩放比例 k  = {r.KMax:F6}");
    Console.WriteLine($"    新宽度          = {r.NewW:F4}");
    Console.WriteLine($"    新高度          = {r.NewH:F4}");
    Console.WriteLine($"    新中心坐标      = {r.NewCenter}");
    Console.WriteLine($"    锚点坐标        = {r.Anchor}");
    Console.WriteLine($"    紧约束          = [{string.Join(", ", r.BindingConstraints)}]");

    // 独立几何验证
    var violations = ResultValidator.Validate(rect, m, bounds, r);
    if (violations.Count == 0)
        Console.WriteLine("    验证结果        = ✓ 所有点在边界内");
    else
    {
        Console.WriteLine("    验证结果        = ✗ 发现越界！");
        foreach (var v in violations)
            Console.WriteLine($"      {v.Point} {v.Axis}={v.Value:F4} 超出 {v.Limit:F4}");
    }
}

// ─── 边界情况测试逻辑 ────────────────────────────────────────────────────────

static void RunEdgeCaseTests(Bounds bounds, double m)
{
    int pass = 0, fail = 0;

    Test("旋转 0° (无旋转)", new SmallRect(400, 300, 100, 60, 0));
    Test("旋转 90°",         new SmallRect(400, 300, 100, 60, Math.PI / 2));
    Test("旋转 45°",         new SmallRect(400, 300, 100, 60, Math.PI / 4));
    Test("旋转 -30°",        new SmallRect(400, 300, 100, 60, -Math.PI / 6));
    Test("矩形贴近左边界",   new SmallRect(60, 300, 80, 60, Math.PI / 6));
    Test("垂线段极长(m=200)",new SmallRect(400, 300, 100, 60, Math.PI / 6), lineM: 200);
    Test("正方形",           new SmallRect(400, 300, 80, 80, Math.PI / 4));

    Console.WriteLine($"\n  结果：{pass} 通过 / {fail} 失败");

    void Test(string name, SmallRect r, double lineM = -1)
    {
        double mVal = lineM < 0 ? m : lineM;
        bool ok = true;
        string detail = "";

        // 对每种单向情况做验证
        foreach (var id in UniCases.All.Keys)
        {
            var res = Solver.SolveUnidirectional(r, mVal, bounds, id);
            if (res is null) continue;
            var violations = ResultValidator.Validate(r, mVal, bounds, res);
            if (violations.Count > 0)
            {
                ok = false;
                detail = $"[{id}] {violations[0].Point}.{violations[0].Axis} 越界";
                break;
            }
        }

        // 双向
        for (int vi = 0; vi < 4 && ok; vi++)
        {
            var res = Solver.SolveBidirectional(r, mVal, bounds, vi);
            if (res is null) continue;
            var violations = ResultValidator.Validate(r, mVal, bounds, res);
            if (violations.Count > 0)
            {
                ok = false;
                detail = $"[Bi V{vi}] {violations[0].Point}.{violations[0].Axis} 越界";
            }
        }

        string status = ok ? "✓" : "✗";
        if (ok) pass++; else fail++;
        Console.WriteLine($"    {status}  {name,-24} {(ok ? "" : "→ " + detail)}");
    }
}
